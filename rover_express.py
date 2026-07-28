#!/usr/bin/env python3
"""Standalone joystick-to-Phidgets drive control for the rover."""

from __future__ import annotations

import argparse
import errno
import logging
import math
import os
import selectors
import signal
import sys
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple


LOG = logging.getLogger("rover_express")

# Hardware identity and timing.
VINT_HUB_SERIAL = 765818
CONTROLLER_WAIT_SECONDS = 30.0
CONTROLLER_RECONNECT_SECONDS = 30.0
CONTROLLER_SCAN_PERIOD_SECONDS = 0.25
RELAY_SETTLE_SECONDS = 10.0
BRAKE_BEFORE_POWER_OFF_SECONDS = 1.0
MOTOR_ATTACH_ATTEMPTS = 5
MOTOR_ATTACH_TIMEOUT_MS = 2_000
MOTOR_ATTACH_RETRY_SECONDS = 1.0
PHIDGET_FAILSAFE_MS = 500
CONTROL_HZ = 50.0

# Drive behavior.
NORMAL_SPEED_LIMIT = 0.75
TURBO_SPEED_LIMIT = 1.0
JOYSTICK_DEADZONE = 0.08
STEERING_EXPO = 1.7
STEERING_LIMIT = 0.55
PIVOT_THROTTLE_THRESHOLD = 0.10
PIVOT_SPEED_LIMIT = 0.40
COMMAND_SLEW_RATE = 1.5
CORNER_STEERING_SCALE = 1.0
MIDDLE_STEERING_SCALE = 0.55
DRIVE_COAST_BRAKING_STRENGTH = 0.0
EXIT_CHORD_HOLD_SECONDS = 2.0
MOTOR_ACCELERATION = 5.0
STALL_VELOCITY = 0.0
TARGET_BRAKING_STRENGTH = 1.0
RELAY_ACTIVE_LOW = False


@dataclass(frozen=True)
class MotorConfig:
    name: str
    side: str
    position: str
    hub_port: int
    relay_pin: int
    direction_sign: float
    channel: int = 0


@dataclass(frozen=True)
class ControllerProfile:
    """Known evdev control mapping for one controller family."""

    name: str
    match_names: Tuple[str, ...]
    throttle_axis: str
    throttle_invert: bool
    steering_axis: str
    steering_invert: bool = False
    deadman_buttons: Tuple[str, ...] = ()
    deadman_axes: Tuple[str, ...] = ()
    turbo_buttons: Tuple[str, ...] = ()
    turbo_axes: Tuple[str, ...] = ()
    exit_buttons: Tuple[str, str] = ("BTN_SELECT", "BTN_START")
    analog_press_threshold: float = 0.5
    initialize_axes_at_center: bool = False

    def axis_names(self) -> Tuple[str, ...]:
        names = (
            self.throttle_axis,
            self.steering_axis,
            *self.deadman_axes,
            *self.turbo_axes,
        )
        return tuple(dict.fromkeys(names))

    def matches_name(self, device_name: str) -> bool:
        normalized = device_name.casefold()
        return any(name.casefold() in normalized for name in self.match_names)


F310_CONTROLLER_PROFILE = ControllerProfile(
    name="Logitech F310",
    match_names=("logitech gamepad f310", "logitech f310", "g f310"),
    throttle_axis="ABS_Y",
    throttle_invert=True,
    steering_axis="ABS_RX",
    deadman_axes=("ABS_Z",),
    turbo_axes=("ABS_RZ",),
    deadman_buttons=("BTN_TL2",),
    turbo_buttons=("BTN_TR2",),
)

LOGITECH_DIRECTINPUT_PROFILE = ControllerProfile(
    name="Logitech DirectInput",
    match_names=("logitech dual action",),
    throttle_axis="ABS_Y",
    throttle_invert=True,
    steering_axis="ABS_Z",
    # DirectInput exposes the shoulder/trigger controls as numbered joystick
    # buttons rather than BTN_TL/BTN_TR-style gamepad buttons.
    deadman_buttons=("BTN_BASE",),
    turbo_buttons=("BTN_BASE2",),
    exit_buttons=("BTN_BASE3", "BTN_BASE4"),
    # This HID driver reports all axes at their minimum until movement events
    # arrive, even when the sticks are physically centered.
    initialize_axes_at_center=True,
)

PS4_CONTROLLER_PROFILE = ControllerProfile(
    name="PS4 controller",
    match_names=("wireless controller", "dualshock", "sony"),
    throttle_axis="ABS_Y",
    throttle_invert=True,
    # NVIDIA's 5.15 Sony driver exposes DS4 right-stick X as ABS_Z.
    steering_axis="ABS_Z",
    # This controller/driver reports physical L2/R2 presses as TL/TR.
    deadman_buttons=("BTN_TL",),
    turbo_buttons=("BTN_TR",),
)

CONTROLLER_PROFILES: Tuple[ControllerProfile, ...] = (
    LOGITECH_DIRECTINPUT_PROFILE,
    F310_CONTROLLER_PROFILE,
    PS4_CONTROLLER_PROFILE,
)


MOTOR_CONFIGS: Tuple[MotorConfig, ...] = (
    MotorConfig("front_left", "left", "front", 0, 32, -1.0),
    MotorConfig("middle_left", "left", "middle", 1, 33, -1.0),
    MotorConfig("rear_left", "left", "rear", 2, 31, -1.0),
    MotorConfig("rear_right", "right", "rear", 3, 7, 1.0),
    MotorConfig("middle_right", "right", "middle", 4, 15, 1.0),
    MotorConfig("front_right", "right", "front", 5, 29, 1.0),
)


def configure_jetson_model_override() -> Optional[str]:
    """Work around Jetson.GPIO releases that predate Orin Nano Super DT names."""
    if os.environ.get("JETSON_MODEL_NAME"):
        return os.environ["JETSON_MODEL_NAME"]

    try:
        with open("/proc/device-tree/compatible", "rb") as compatible_file:
            compatibles = compatible_file.read().decode(
                "ascii", errors="ignore"
            ).split("\0")
    except OSError:
        return None

    # Jetson.GPIO 2.1.7 knows p3767-0005, but not the newer "-super" suffix.
    if any("p3767-0005" in compatible for compatible in compatibles):
        os.environ["JETSON_MODEL_NAME"] = "JETSON_ORIN_NANO"
        return os.environ["JETSON_MODEL_NAME"]
    return None


def capability_codes(entries: Iterable[object]) -> Set[int]:
    """Extract evdev codes from either integers or (code, info) pairs."""
    codes: Set[int] = set()
    for entry in entries:
        code = entry[0] if isinstance(entry, tuple) else entry
        codes.add(int(code))
    return codes


def relay_is_high(enabled: bool, active_low: bool = RELAY_ACTIVE_LOW) -> bool:
    return not enabled if active_low else enabled


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def apply_deadzone(value: float, deadzone: float = JOYSTICK_DEADZONE) -> float:
    """Apply a radial-style one-dimensional deadzone and preserve full range."""
    value = clamp(value, -1.0, 1.0)
    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    scaled = (magnitude - deadzone) / (1.0 - deadzone)
    return math.copysign(scaled, value)


def normalize_axis(value: int, minimum: int, maximum: int) -> float:
    """Normalize an evdev absolute axis to [-1, 1]."""
    if maximum <= minimum:
        return 0.0
    midpoint = (minimum + maximum) / 2.0
    half_range = (maximum - minimum) / 2.0
    return clamp((value - midpoint) / half_range, -1.0, 1.0)


def mix_differential_drive(
    throttle: float,
    steering: float,
    speed_limit: float,
) -> Tuple[float, float]:
    """Mix joystick commands while preserving their ratio when saturated."""
    left = throttle + steering
    right = throttle - steering
    scale = max(1.0, abs(left), abs(right))
    limit = clamp(speed_limit, 0.0, 1.0)
    return (left / scale * limit, right / scale * limit)


def shape_steering(
    steering: float,
    exponent: float = STEERING_EXPO,
    limit: float = STEERING_LIMIT,
) -> float:
    """Reduce steering sensitivity near center while retaining full-stick control."""
    steering = clamp(steering, -1.0, 1.0)
    exponent = max(1.0, exponent)
    limit = clamp(limit, 0.0, 1.0)
    return math.copysign(abs(steering) ** exponent * limit, steering)


def drive_commands(
    throttle: float,
    steering: float,
    deadman: bool,
    turbo: bool,
) -> Tuple[float, float]:
    """Use the controller's dead-man trigger as the only movement gate."""
    if not deadman:
        return (0.0, 0.0)

    # Treat the small band around neutral as an intentional pivot command.
    # Outside that band, an inside wheel may slow to zero but cannot reverse;
    # this avoids turning a moving curve into a high-scrub partial pivot.
    pivoting = abs(throttle) < PIVOT_THROTTLE_THRESHOLD
    effective_throttle = 0.0 if pivoting else throttle
    effective_steering = shape_steering(steering)
    limit = TURBO_SPEED_LIMIT if turbo else NORMAL_SPEED_LIMIT
    left, right = mix_differential_drive(
        effective_throttle,
        effective_steering,
        limit,
    )

    if pivoting:
        return (
            clamp(left, -PIVOT_SPEED_LIMIT, PIVOT_SPEED_LIMIT),
            clamp(right, -PIVOT_SPEED_LIMIT, PIVOT_SPEED_LIMIT),
        )
    if effective_throttle > 0.0:
        return (max(0.0, left), max(0.0, right))
    return (min(0.0, left), min(0.0, right))


def move_towards(current: float, target: float, max_delta: float) -> float:
    """Move a scalar toward its target without overshooting."""
    max_delta = max(0.0, max_delta)
    return clamp(target, current - max_delta, current + max_delta)


def axle_steering_scale(
    position: str,
    corner_scale: float = CORNER_STEERING_SCALE,
    middle_scale: float = MIDDLE_STEERING_SCALE,
) -> float:
    """Scale steering only: corners stay strong, middle wheels unload."""
    if position == "middle":
        return clamp(middle_scale, 0.0, 1.0)
    return clamp(corner_scale, 0.0, 1.0)


def axle_weighted_command(
    position: str,
    side: str,
    left: float,
    right: float,
) -> float:
    """Apply axle weighting to steering without changing straight throttle."""
    throttle_component = (left + right) / 2.0
    steering_component = (left - right) / 2.0
    steering_component *= axle_steering_scale(position)
    if side == "left":
        return clamp(throttle_component + steering_component, -1.0, 1.0)
    return clamp(throttle_component - steering_component, -1.0, 1.0)


class DriveSlewLimiter:
    """Rate-limit ordinary drive commands; callers bypass it for safety stops."""

    def __init__(self, rate: float = COMMAND_SLEW_RATE) -> None:
        self.rate = max(0.0, rate)
        self.left = 0.0
        self.right = 0.0

    def reset(self) -> Tuple[float, float]:
        self.left = 0.0
        self.right = 0.0
        return (self.left, self.right)

    def update(
        self,
        left_target: float,
        right_target: float,
        elapsed: float,
    ) -> Tuple[float, float]:
        max_delta = self.rate * max(0.0, elapsed)
        self.left = move_towards(self.left, left_target, max_delta)
        self.right = move_towards(self.right, right_target, max_delta)
        return (self.left, self.right)


def valid_motor_topology(motors: Iterable[MotorConfig]) -> bool:
    sides = {motor.side for motor in motors}
    return "left" in sides and "right" in sides


class HoldChord:
    def __init__(self, hold_seconds: float) -> None:
        self.hold_seconds = hold_seconds
        self.started_at: Optional[float] = None

    def reset(self) -> None:
        self.started_at = None

    def update(self, pressed: bool, now: float) -> bool:
        if not pressed:
            self.started_at = None
            return False
        if self.started_at is None:
            self.started_at = now
            return False
        return now - self.started_at >= self.hold_seconds


class RelayController:
    """Controls the six motor relays through Jetson GPIO."""

    def __init__(
        self,
        motor_configs: Sequence[MotorConfig],
        active_low: bool = RELAY_ACTIVE_LOW,
    ) -> None:
        model_override = configure_jetson_model_override()
        if model_override:
            LOG.info("Using Jetson GPIO model override: %s", model_override)
        try:
            import Jetson.GPIO as GPIO
        except ImportError as exc:
            raise RuntimeError(
                "Jetson.GPIO is not installed; cannot control motor relays"
            ) from exc

        self.gpio = GPIO
        self.motor_configs = tuple(motor_configs)
        self.active_low = active_low
        self.initialized = False
        self.powered: Set[str] = set()

    def initialize(self) -> None:
        self.gpio.setwarnings(False)
        self.gpio.setmode(self.gpio.BOARD)
        off_level = (
            self.gpio.HIGH
            if relay_is_high(False, self.active_low)
            else self.gpio.LOW
        )
        for motor in self.motor_configs:
            self.gpio.setup(
                motor.relay_pin, self.gpio.OUT, initial=off_level
            )
        self.initialized = True
        self.all_off()
        LOG.info("All motor relays initialized OFF")

    def set_power(self, motor: MotorConfig, enabled: bool) -> None:
        if not self.initialized:
            raise RuntimeError("Relay controller is not initialized")
        level = (
            self.gpio.HIGH
            if relay_is_high(enabled, self.active_low)
            else self.gpio.LOW
        )
        self.gpio.output(motor.relay_pin, level)
        if enabled:
            self.powered.add(motor.name)
        else:
            self.powered.discard(motor.name)

    def all_on(self) -> None:
        LOG.info("Turning all motor relays ON")
        for motor in self.motor_configs:
            self.set_power(motor, True)

    def all_off(self) -> None:
        if not self.initialized:
            return
        for motor in self.motor_configs:
            try:
                self.set_power(motor, False)
            except Exception:
                LOG.exception("Failed to turn relay OFF for %s", motor.name)
        LOG.info("All motor relays OFF")

    def readback(self) -> Dict[str, int]:
        if not self.initialized:
            raise RuntimeError("Relay controller is not initialized")
        return {
            motor.name: int(self.gpio.input(motor.relay_pin))
            for motor in self.motor_configs
        }

    def cleanup(self) -> None:
        if not self.initialized:
            return
        self.all_off()
        try:
            self.gpio.cleanup()
        finally:
            self.initialized = False
            self.powered.clear()


@dataclass
class AttachedMotor:
    config: MotorConfig
    channel: object
    braking_strength: Optional[float] = None


class MotorManager:
    """Owns Phidgets channels and keeps failures isolated per wheel."""

    def __init__(
        self,
        motor_configs: Sequence[MotorConfig],
        serial_number: int = VINT_HUB_SERIAL,
    ) -> None:
        try:
            from Phidget22.Devices.BLDCMotor import BLDCMotor
        except ImportError as exc:
            raise RuntimeError(
                "Phidget22 is not installed; cannot control BLDC motors"
            ) from exc

        self.bldc_motor_class = BLDCMotor
        self.motor_configs = tuple(motor_configs)
        self.serial_number = serial_number
        self.attached: Dict[str, AttachedMotor] = {}
        self._failed_names: Set[str] = set()
        self._failure_lock = threading.Lock()

    def _record_failure(self, motor_name: str, reason: str) -> None:
        with self._failure_lock:
            self._failed_names.add(motor_name)
        LOG.error("%s is no longer usable: %s", motor_name, reason)

    def _configure_channel(self, attached: AttachedMotor) -> None:
        channel = attached.channel
        channel.setTargetVelocity(0.0)

        min_acceleration = channel.getMinAcceleration()
        max_acceleration = channel.getMaxAcceleration()
        acceleration = clamp(
            MOTOR_ACCELERATION, min_acceleration, max_acceleration
        )
        channel.setAcceleration(acceleration)
        channel.setStallVelocity(STALL_VELOCITY)
        channel.setTargetBrakingStrength(TARGET_BRAKING_STRENGTH)
        attached.braking_strength = TARGET_BRAKING_STRENGTH

        try:
            channel.setFailsafeBrakingEnabled(True)
        except Exception as exc:
            LOG.info(
                "%s firmware lacks optional failsafe braking configuration "
                "(%s); software disconnect stops still use braking",
                attached.config.name,
                str(exc).splitlines()[0],
            )

        LOG.info(
            "Configured %s: port=%d direction=%+.0f acceleration=%.2f",
            attached.config.name,
            attached.config.hub_port,
            attached.config.direction_sign,
            acceleration,
        )

    def enable_failsafes(self) -> None:
        """Enable watchdogs only after slow, sequential attachment is complete."""
        for attached in self.attached.values():
            channel = attached.channel
            try:
                min_failsafe = channel.getMinFailsafeTime()
                max_failsafe = channel.getMaxFailsafeTime()
                failsafe_ms = int(
                    clamp(PHIDGET_FAILSAFE_MS, min_failsafe, max_failsafe)
                )
                channel.enableFailsafe(failsafe_ms)
                channel.resetFailsafe()
                LOG.info(
                    "Enabled %d ms failsafe for %s",
                    failsafe_ms,
                    attached.config.name,
                )
            except Exception as exc:
                LOG.warning(
                    "%s could not enable the Phidgets failsafe: %s",
                    attached.config.name,
                    exc,
                )

    def _new_channel(self, config: MotorConfig) -> object:
        channel = self.bldc_motor_class()
        channel.setDeviceSerialNumber(self.serial_number)
        channel.setHubPort(config.hub_port)
        channel.setChannel(config.channel)

        def on_detach(_channel: object, name: str = config.name) -> None:
            self._record_failure(name, "Phidgets detach event")

        def on_error(
            _channel: object,
            code: object,
            description: str,
            name: str = config.name,
        ) -> None:
            LOG.error("%s Phidgets error %s: %s", name, code, description)

        channel.setOnDetachHandler(on_detach)
        channel.setOnErrorHandler(on_error)
        return channel

    @staticmethod
    def _close_channel(channel: object) -> None:
        # Prevent an intentional close from becoming a stale detach event.
        try:
            channel.setOnDetachHandler(None)
        except Exception:
            pass
        try:
            channel.setOnErrorHandler(None)
        except Exception:
            pass
        try:
            channel.close()
        except Exception:
            pass

    def attach_all(
        self,
        stop_event: threading.Event,
        on_unavailable: Optional[Callable[[MotorConfig], None]] = None,
    ) -> List[MotorConfig]:
        self.close_all()
        for config in self.motor_configs:
            if stop_event.is_set():
                break
            if not self._attach_one(config, stop_event) and on_unavailable:
                on_unavailable(config)
        return self.active_configs()

    def _attach_one(
        self, config: MotorConfig, stop_event: threading.Event
    ) -> bool:
        for attempt in range(1, MOTOR_ATTACH_ATTEMPTS + 1):
            if stop_event.is_set():
                return False

            channel = None
            try:
                LOG.info(
                    "Attaching %s on hub port %d (attempt %d/%d)",
                    config.name,
                    config.hub_port,
                    attempt,
                    MOTOR_ATTACH_ATTEMPTS,
                )
                channel = self._new_channel(config)
                channel.openWaitForAttachment(MOTOR_ATTACH_TIMEOUT_MS)
                attached = AttachedMotor(config, channel)
                self._configure_channel(attached)
                self.attached[config.name] = attached
                return True
            except Exception as exc:
                LOG.warning(
                    "Attachment failed for %s on attempt %d: %s",
                    config.name,
                    attempt,
                    exc,
                )
                if channel is not None:
                    self._close_channel(channel)
                if attempt < MOTOR_ATTACH_ATTEMPTS:
                    stop_event.wait(MOTOR_ATTACH_RETRY_SECONDS)

        LOG.error("Skipping unavailable motor %s", config.name)
        return False

    def active_configs(self) -> List[MotorConfig]:
        return [attached.config for attached in self.attached.values()]

    def topology_is_valid(self) -> bool:
        return valid_motor_topology(self.active_configs())

    def describe_topology(self) -> str:
        left = [
            motor.config.position
            for motor in self.attached.values()
            if motor.config.side == "left"
        ]
        right = [
            motor.config.position
            for motor in self.attached.values()
            if motor.config.side == "right"
        ]
        return f"left={left or ['none']} right={right or ['none']}"

    def consume_failures(self) -> List[MotorConfig]:
        with self._failure_lock:
            failed_names = set(self._failed_names)
            self._failed_names.clear()

        failed_configs: List[MotorConfig] = []
        for name, attached in list(self.attached.items()):
            if name not in failed_names:
                try:
                    if not attached.channel.getAttached():
                        failed_names.add(name)
                except Exception:
                    failed_names.add(name)

        for name in failed_names:
            attached = self.attached.pop(name, None)
            if attached is None:
                continue
            failed_configs.append(attached.config)
            self._close_channel(attached.channel)
        return failed_configs

    @staticmethod
    def _set_braking_strength(
        attached: AttachedMotor,
        strength: float,
    ) -> None:
        if attached.braking_strength == strength:
            return
        attached.channel.setTargetBrakingStrength(strength)
        attached.braking_strength = strength

    def command(self, left: float, right: float) -> List[MotorConfig]:
        maneuvering = max(abs(left), abs(right)) > 1e-9
        middle_sides = {
            attached.config.side
            for attached in self.attached.values()
            if attached.config.position == "middle"
        }
        distribute_by_axle = middle_sides == {"left", "right"}
        for name, attached in list(self.attached.items()):
            side_command = (
                axle_weighted_command(
                    attached.config.position,
                    attached.config.side,
                    left,
                    right,
                )
                if distribute_by_axle
                else (left if attached.config.side == "left" else right)
            )
            target = clamp(
                side_command * attached.config.direction_sign,
                -1.0,
                1.0,
            )
            try:
                # Middle wheels get the reduced steering command and are
                # allowed to freewheel during maneuvers. Corners stay driven
                # as the primary turning wheels. Centered controls brake all.
                braking_strength = (
                    DRIVE_COAST_BRAKING_STRENGTH
                    if maneuvering
                    and distribute_by_axle
                    and attached.config.position == "middle"
                    else TARGET_BRAKING_STRENGTH
                )
                self._set_braking_strength(attached, braking_strength)
                attached.channel.setTargetVelocity(target)
                try:
                    attached.channel.resetFailsafe()
                except Exception:
                    # Some devices/firmware may not have an enabled failsafe.
                    pass
            except Exception as exc:
                self._record_failure(name, f"command failed: {exc}")
        return self.consume_failures()

    def stop_once(self) -> List[MotorConfig]:
        for name, attached in list(self.attached.items()):
            try:
                self._set_braking_strength(
                    attached,
                    TARGET_BRAKING_STRENGTH,
                )
                attached.channel.setTargetVelocity(0.0)
                try:
                    attached.channel.resetFailsafe()
                except Exception:
                    pass
            except Exception as exc:
                self._record_failure(name, f"stop command failed: {exc}")
        return self.consume_failures()

    def brake_for(self, duration: float) -> None:
        LOG.info("Commanding zero velocity with braking for %.1f second(s)", duration)
        deadline = time.monotonic() + duration
        while self.attached and time.monotonic() < deadline:
            self.stop_once()
            # Cleanup braking remains paced even after a termination signal.
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))

    def close_all(self) -> None:
        for attached in list(self.attached.values()):
            try:
                attached.channel.setTargetVelocity(0.0)
            except Exception:
                pass
            self._close_channel(attached.channel)
        self.attached.clear()
        with self._failure_lock:
            self._failed_names.clear()


class Gamepad:
    """Small evdev adapter using a detected controller profile."""

    def __init__(
        self,
        device: object,
        ecodes: object,
        profile: ControllerProfile,
    ) -> None:
        self.device = device
        self.ecodes = ecodes
        self.profile = profile
        self.selector = selectors.DefaultSelector()
        self.selector.register(device.fd, selectors.EVENT_READ)
        self.axis_values: Dict[int, int] = {}
        self.axis_info: Dict[int, object] = {}
        self.pressed_keys: Set[int] = set()
        self.disconnected = False
        self._refresh_state()

    @property
    def name(self) -> str:
        return str(self.device.name)

    @property
    def path(self) -> str:
        return str(self.device.path)

    def _code(self, name: str) -> int:
        return int(getattr(self.ecodes, name))

    def _refresh_state(self) -> None:
        for axis_name in self.profile.axis_names():
            code = self._code(axis_name)
            info = self.device.absinfo(code)
            self.axis_info[code] = info
            value = info.value
            if self.profile.initialize_axes_at_center and info.max > info.min:
                value = int(round((info.min + info.max) / 2.0))
            self.axis_values[code] = value
        try:
            self.pressed_keys = set(self.device.active_keys())
        except Exception:
            self.pressed_keys.clear()

    def _axis(self, code: int, invert: bool = False) -> float:
        info = self.axis_info[code]
        value = self.axis_values[code]
        normalized = normalize_axis(value, info.min, info.max)
        if invert:
            normalized *= -1.0
        return apply_deadzone(normalized)

    def _analog_pressed(self, axis_name: str) -> bool:
        code = self._code(axis_name)
        info = self.axis_info.get(code)
        if info is None:
            return False
        value = self.axis_values.get(code, getattr(info, "value", info.min))
        if info.max <= info.min:
            return False
        pressure = clamp(
            (value - info.min) / (info.max - info.min),
            0.0,
            1.0,
        )
        return pressure >= self.profile.analog_press_threshold

    def _pressed(
        self,
        button_names: Sequence[str],
        axis_names: Sequence[str],
    ) -> bool:
        for button_name in button_names:
            code = getattr(self.ecodes, button_name, None)
            if code is not None and code in self.pressed_keys:
                return True
        return any(self._analog_pressed(axis_name) for axis_name in axis_names)

    @property
    def throttle(self) -> float:
        return self._axis(
            self._code(self.profile.throttle_axis),
            invert=self.profile.throttle_invert,
        )

    @property
    def steering(self) -> float:
        return self._axis(
            self._code(self.profile.steering_axis),
            invert=self.profile.steering_invert,
        )

    @property
    def deadman(self) -> bool:
        return self._pressed(
            self.profile.deadman_buttons,
            self.profile.deadman_axes,
        )

    @property
    def turbo(self) -> bool:
        return self._pressed(
            self.profile.turbo_buttons,
            self.profile.turbo_axes,
        )

    @property
    def exit_chord(self) -> bool:
        return all(
            getattr(self.ecodes, button_name, None) in self.pressed_keys
            for button_name in self.profile.exit_buttons
        )

    def poll(self, timeout: float) -> bool:
        if self.disconnected:
            return False
        if not os.path.exists(self.path):
            self.disconnected = True
            return False

        try:
            ready = self.selector.select(timeout)
            if not ready:
                return True
            for event in self.device.read():
                if (
                    event.type == self.ecodes.EV_ABS
                    and event.code in self.axis_values
                ):
                    self.axis_values[event.code] = event.value
                elif event.type == self.ecodes.EV_KEY:
                    if event.value:
                        self.pressed_keys.add(event.code)
                    else:
                        self.pressed_keys.discard(event.code)
                elif (
                    event.type == self.ecodes.EV_SYN
                    and event.code == self.ecodes.SYN_DROPPED
                ):
                    self._refresh_state()
            return True
        except BlockingIOError:
            return True
        except OSError as exc:
            if exc.errno not in (errno.ENODEV, errno.EBADF, errno.EIO):
                LOG.warning("Controller read failed: %s", exc)
            self.disconnected = True
            return False

    def close(self) -> None:
        try:
            self.selector.unregister(self.device.fd)
        except Exception:
            pass
        self.selector.close()
        try:
            self.device.close()
        except Exception:
            pass
        self.disconnected = True


class GamepadFinder:
    def __init__(self) -> None:
        try:
            from evdev import InputDevice, ecodes, list_devices
        except ImportError as exc:
            raise RuntimeError(
                "python-evdev is not installed; cannot read a gamepad"
            ) from exc
        self.input_device_class = InputDevice
        self.ecodes = ecodes
        self.list_devices = list_devices
        self._permission_warning_shown = False

    def _code(self, name: str) -> Optional[int]:
        value = getattr(self.ecodes, name, None)
        return int(value) if value is not None else None

    def _code_label(self, table_name: str, code: Optional[int], name: str) -> str:
        if code is None:
            return name
        table = getattr(self.ecodes, table_name, {})
        return str(table.get(code, name))

    def _buttons_present(
        self,
        names: Sequence[str],
        key_codes: Set[int],
    ) -> bool:
        return any(
            code is not None and code in key_codes
            for code in (self._code(name) for name in names)
        )

    def _axes_present(self, names: Sequence[str], abs_codes: Set[int]) -> bool:
        return any(
            code is not None and code in abs_codes
            for code in (self._code(name) for name in names)
        )

    def _profile_compatibility(
        self,
        device: object,
        profile: ControllerProfile,
    ) -> Tuple[bool, List[str], List[str]]:
        capabilities = device.capabilities()
        abs_codes = capability_codes(capabilities.get(self.ecodes.EV_ABS, []))
        key_codes = capability_codes(capabilities.get(self.ecodes.EV_KEY, []))

        missing_axes = [
            self._code_label("ABS", code, axis_name)
            for axis_name in (profile.throttle_axis, profile.steering_axis)
            for code in (self._code(axis_name),)
            if code is None or code not in abs_codes
        ]

        missing_keys: List[str] = []
        for button_name in profile.exit_buttons:
            code = self._code(button_name)
            if code is None or code not in key_codes:
                missing_keys.append(
                    self._code_label("BTN", code, button_name)
                )

        control_options = (
            (
                profile.deadman_buttons,
                profile.deadman_axes,
                "dead-man",
            ),
            (
                profile.turbo_buttons,
                profile.turbo_axes,
                "turbo",
            ),
        )
        for button_names, axis_names, label in control_options:
            if self._buttons_present(
                button_names, key_codes
            ) or self._axes_present(axis_names, abs_codes):
                continue
            axis_labels = [
                self._code_label("ABS", self._code(name), name)
                for name in axis_names
            ]
            button_labels = [
                self._code_label("BTN", self._code(name), name)
                for name in button_names
            ]
            if axis_labels:
                missing_axes.append(f"{label}: {' or '.join(axis_labels)}")
            if button_labels:
                missing_keys.append(f"{label}: {' or '.join(button_labels)}")

        return not missing_axes and not missing_keys, missing_axes, missing_keys

    def _matching_profile(
        self, device: object
    ) -> Tuple[Optional[ControllerProfile], List[str], List[str]]:
        candidates: List[Tuple[int, ControllerProfile]] = []
        closest_missing_axes: List[str] = []
        closest_missing_keys: List[str] = []
        closest_score = -1

        for index, profile in enumerate(CONTROLLER_PROFILES):
            compatible, missing_axes, missing_keys = self._profile_compatibility(
                device, profile
            )
            score = len(missing_axes) + len(missing_keys)
            if closest_score < 0 or score < closest_score:
                closest_score = score
                closest_missing_axes = missing_axes
                closest_missing_keys = missing_keys
            if not compatible:
                continue
            priority = len(CONTROLLER_PROFILES) - index
            if profile.matches_name(str(device.name)):
                priority += 100
            candidates.append((priority, profile))

        if not candidates:
            return None, closest_missing_axes, closest_missing_keys
        candidates.sort(key=lambda item: item[0], reverse=True)
        return candidates[0][1], [], []

    def _is_compatible(self, device: object) -> bool:
        profile, _, _ = self._matching_profile(device)
        return profile is not None

    def find(self) -> Optional[Gamepad]:
        try:
            paths = self.list_devices()
        except PermissionError:
            if not self._permission_warning_shown:
                LOG.error(
                    "Cannot scan /dev/input; add the service user to the input group"
                )
                self._permission_warning_shown = True
            return None

        for path in paths:
            device = None
            try:
                device = self.input_device_class(path)
                profile, _, _ = self._matching_profile(device)
                if profile is not None:
                    gamepad = Gamepad(device, self.ecodes, profile)
                    device = None
                    return gamepad
            except PermissionError:
                if not self._permission_warning_shown:
                    LOG.error("Permission denied opening controller device %s", path)
                    self._permission_warning_shown = True
            except OSError:
                pass
            finally:
                if device is not None and getattr(device, "fd", -1) >= 0:
                    device.close()
        return None

    def wait_for_gamepad(
        self,
        timeout: float,
        stop_event: threading.Event,
        label: str,
    ) -> Optional[Gamepad]:
        LOG.info("Waiting up to %.0f seconds for %s", timeout, label)
        deadline = time.monotonic() + timeout
        while not stop_event.is_set() and time.monotonic() < deadline:
            gamepad = self.find()
            if gamepad is not None:
                LOG.info(
                    "Controller connected: %s (%s) using %s mapping",
                    gamepad.name,
                    gamepad.path,
                    gamepad.profile.name,
                )
                return gamepad
            stop_event.wait(
                min(CONTROLLER_SCAN_PERIOD_SECONDS, deadline - time.monotonic())
            )
        return None

    def list_compatible(
        self,
    ) -> List[Tuple[str, str, Optional[str], List[str], List[str]]]:
        devices: List[Tuple[str, str, Optional[str], List[str], List[str]]] = []
        for path in self.list_devices():
            device = self.input_device_class(path)
            try:
                profile, missing_axes, missing_keys = self._matching_profile(
                    device
                )
                devices.append(
                    (
                        path,
                        str(device.name),
                        profile.name if profile is not None else None,
                        missing_axes,
                        missing_keys,
                    )
                )
            finally:
                device.close()
        return devices


class RoverExpress:
    def __init__(self) -> None:
        self.stop_event = threading.Event()
        self.relays: Optional[RelayController] = None
        self.motors: Optional[MotorManager] = None
        self.gamepad: Optional[Gamepad] = None
        self.cleaned_up = False

    def request_stop(self, signum: int, _frame: object) -> None:
        LOG.warning("Received signal %d; stopping rover express", signum)
        self.stop_event.set()

    def install_signal_handlers(self) -> None:
        signal.signal(signal.SIGINT, self.request_stop)
        signal.signal(signal.SIGTERM, self.request_stop)

    def _power_and_attach(self) -> bool:
        assert self.relays is not None
        assert self.motors is not None
        self.relays.all_on()
        if self.stop_event.wait(RELAY_SETTLE_SECONDS):
            return False

        active = self.motors.attach_all(
            self.stop_event,
            on_unavailable=lambda config: self.relays.set_power(config, False),
        )
        active_names = {motor.name for motor in active}
        for config in MOTOR_CONFIGS:
            if config.name not in active_names:
                self.relays.set_power(config, False)

        LOG.info(
            "Motor inventory complete: %d attached; %s",
            len(active),
            self.motors.describe_topology(),
        )
        if not valid_motor_topology(active):
            LOG.error(
                "Invalid drive topology: at least one motor per side is required"
            )
            return False
        self.motors.enable_failsafes()
        return True

    def _stop_and_power_off(self) -> None:
        if self.motors is not None:
            self.motors.brake_for(BRAKE_BEFORE_POWER_OFF_SECONDS)
        if self.relays is not None:
            self.relays.all_off()
        if self.motors is not None:
            self.motors.close_all()

    def _handle_motor_losses(
        self, failed: Sequence[MotorConfig]
    ) -> bool:
        if not failed:
            return True
        assert self.relays is not None
        assert self.motors is not None

        additional_failures = self.motors.stop_once()
        all_failures = {config.name: config for config in failed}
        all_failures.update(
            {config.name: config for config in additional_failures}
        )
        for config in all_failures.values():
            self.relays.set_power(config, False)
        LOG.warning(
            "Stopped after motor loss; remaining topology: %s",
            self.motors.describe_topology(),
        )
        if not self.motors.topology_is_valid():
            LOG.error("Motor loss left no valid left/right drive pair")
            return False
        LOG.warning("Drive can resume while the dead-man trigger is held")
        return True

    def _drive_session(self) -> str:
        assert self.gamepad is not None
        assert self.motors is not None

        exit_hold = HoldChord(EXIT_CHORD_HOLD_SECONDS)
        slew_limiter = DriveSlewLimiter()
        period = 1.0 / CONTROL_HZ
        last_command_at = time.monotonic()
        LOG.info("Drive ready: hold L2/LT to move; release it to stop")

        while not self.stop_event.is_set():
            loop_started = time.monotonic()
            if not self.gamepad.poll(period):
                LOG.warning("Controller disconnected")
                return "disconnected"

            throttle = self.gamepad.throttle
            steering = self.gamepad.steering

            if exit_hold.update(self.gamepad.exit_chord, loop_started):
                LOG.warning("Options + Share held for two seconds; exiting")
                return "exit"

            preexisting_failures = self.motors.consume_failures()
            if not self._handle_motor_losses(preexisting_failures):
                return "invalid_topology"
            if preexisting_failures:
                slew_limiter.reset()

            left_target, right_target = drive_commands(
                throttle,
                steering,
                self.gamepad.deadman,
                self.gamepad.turbo,
            )
            command_at = time.monotonic()
            elapsed_since_command = command_at - last_command_at
            last_command_at = command_at
            if self.gamepad.deadman:
                left, right = slew_limiter.update(
                    left_target,
                    right_target,
                    elapsed_since_command,
                )
            else:
                # A released dead-man is a safety stop, never a smoothed input.
                left, right = slew_limiter.reset()

            command_failures = self.motors.command(left, right)
            if not self._handle_motor_losses(command_failures):
                return "invalid_topology"
            if command_failures:
                slew_limiter.reset()

            elapsed = time.monotonic() - loop_started
            if elapsed < period:
                self.stop_event.wait(period - elapsed)

        return "exit"

    def cleanup(self) -> None:
        if self.cleaned_up:
            return
        self.cleaned_up = True
        if self.gamepad is not None:
            self.gamepad.close()
            self.gamepad = None
        try:
            self._stop_and_power_off()
        finally:
            if self.relays is not None:
                self.relays.cleanup()

    def run(self) -> int:
        self.install_signal_handlers()
        finder = GamepadFinder()
        self.relays = RelayController(MOTOR_CONFIGS)
        self.relays.initialize()
        self.motors = MotorManager(MOTOR_CONFIGS)

        try:
            self.gamepad = finder.wait_for_gamepad(
                CONTROLLER_WAIT_SECONDS,
                self.stop_event,
                "a compatible controller",
            )
            if self.gamepad is None:
                if self.stop_event.is_set():
                    LOG.info("Stopped while waiting for a controller")
                else:
                    LOG.warning(
                        "No controller connected within %.0f seconds; exiting",
                        CONTROLLER_WAIT_SECONDS,
                    )
                return 0

            while not self.stop_event.is_set():
                if not self._power_and_attach():
                    return 2

                result = self._drive_session()
                self._stop_and_power_off()

                if result in ("exit", "invalid_topology"):
                    return 0 if result == "exit" else 2

                self.gamepad.close()
                self.gamepad = None
                self.gamepad = finder.wait_for_gamepad(
                    CONTROLLER_RECONNECT_SECONDS,
                    self.stop_event,
                    "controller reconnection",
                )
                if self.gamepad is None:
                    if not self.stop_event.is_set():
                        LOG.warning(
                            "Controller did not reconnect within %.0f seconds; exiting",
                            CONTROLLER_RECONNECT_SECONDS,
                        )
                    return 0
            return 0
        finally:
            self.cleanup()


def configure_logging(verbose: bool) -> None:
    logging.basicConfig(
        level=logging.DEBUG if verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )


def monitor_controller() -> int:
    """Display mapped controls without initializing relays or motors."""
    stop_event = threading.Event()
    finder = GamepadFinder()
    gamepad = finder.wait_for_gamepad(
        CONTROLLER_WAIT_SECONDS,
        stop_event,
        "a compatible controller",
    )
    if gamepad is None:
        print(
            f"No compatible controller connected within "
            f"{CONTROLLER_WAIT_SECONDS:.0f} seconds."
        )
        return 1

    print(
        "Controller monitor only: relays and motors are not initialized.\n"
        f"Using {gamepad.profile.name} mapping for {gamepad.name}.\n"
        "Move each stick and press L2/LT and R2/RT. Press Ctrl-C to exit."
    )
    previous: Optional[Tuple[float, float, bool, bool]] = None
    try:
        while gamepad.poll(0.05):
            state = (
                round(gamepad.throttle, 3),
                round(gamepad.steering, 3),
                gamepad.deadman,
                gamepad.turbo,
            )
            if state != previous:
                throttle, steering, deadman, turbo = state
                print(
                    f"throttle={throttle:+.3f}  "
                    f"steering={steering:+.3f}  "
                    f"deadman={'ON ' if deadman else 'OFF'}  "
                    f"turbo={'ON' if turbo else 'OFF'}"
                )
                previous = state
        print("Controller disconnected.")
        return 1
    except KeyboardInterrupt:
        print("\nController monitor stopped.")
        return 0
    finally:
        gamepad.close()


def diagnose_hardware(scan_seconds: float) -> int:
    """Power relays, enumerate channels, and probe BLDC opens at zero velocity."""
    try:
        from Phidget22.Devices.BLDCMotor import BLDCMotor
        from Phidget22.Devices.Manager import Manager
    except ImportError as exc:
        raise RuntimeError(
            "Phidget22 is not installed; cannot enumerate hardware"
        ) from exc

    relays = RelayController(MOTOR_CONFIGS)
    manager = Manager()
    manager_open = False
    discovered: Dict[Tuple[int, int, int, str], Dict[str, object]] = {}
    lock = threading.Lock()

    def on_attach(_manager: object, phidget: object) -> None:
        try:
            record = {
                "serial": phidget.getDeviceSerialNumber(),
                "hub_port": phidget.getHubPort(),
                "channel": phidget.getChannel(),
                "channel_class": phidget.getChannelClassName(),
                "channel_name": phidget.getChannelName(),
                "device_name": phidget.getDeviceName(),
                "sku": phidget.getDeviceSKU(),
            }
            key = (
                int(record["serial"]),
                int(record["hub_port"]),
                int(record["channel"]),
                str(record["channel_class"]),
            )
            with lock:
                discovered[key] = record
        except Exception:
            LOG.exception("Failed to read an attached Phidgets channel")

    try:
        relays.initialize()
        off_probe_channels: Dict[int, object] = {}
        for config in MOTOR_CONFIGS:
            channel = BLDCMotor()
            try:
                channel.setDeviceSerialNumber(VINT_HUB_SERIAL)
                channel.setHubPort(config.hub_port)
                channel.setChannel(config.channel)
                channel.setIsHubPortDevice(False)
                channel.open()
                off_probe_channels[config.hub_port] = channel
            except Exception:
                pass

        off_deadline = time.monotonic() + 5.0
        while time.monotonic() < off_deadline:
            if all(
                channel.getAttached()
                for channel in off_probe_channels.values()
            ):
                break
            time.sleep(0.05)

        off_open_ports = {
            port
            for port, channel in off_probe_channels.items()
            if channel.getAttached()
        }
        print(
            "Relay-OFF probe BLDC ports open "
            f"(GPIO {'HIGH' if relay_is_high(False) else 'LOW'}): "
            f"{sorted(off_open_ports)}"
        )
        for channel in off_probe_channels.values():
            try:
                if channel.getAttached():
                    channel.setTargetVelocity(0.0)
            except Exception:
                pass
            try:
                channel.close()
            except Exception:
                pass

        relays.all_on()
        print(
            "Relay ON GPIO readback "
            f"({'LOW' if RELAY_ACTIVE_LOW else 'HIGH'}=ON): "
            f"{relays.readback()}"
        )
        LOG.info(
            "Diagnostic only: relays ON, motor probes remain at zero velocity"
        )
        time.sleep(RELAY_SETTLE_SECONDS)
        manager.setOnAttachHandler(on_attach)
        manager.open()
        manager_open = True
        LOG.info("Scanning Phidgets channels for %.1f seconds", scan_seconds)
        time.sleep(scan_seconds)
        manager.close()
        manager_open = False

        print("Phidgets channel inventory:")
        if not discovered:
            print("  no channels discovered")
            return 2

        for record in sorted(
            discovered.values(),
            key=lambda item: (
                int(item["serial"]),
                int(item["hub_port"]),
                str(item["channel_class"]),
                int(item["channel"]),
            ),
        ):
            print(
                "  serial={serial} port={hub_port} channel={channel} "
                "class={channel_class} sku={sku} device={device_name}".format(
                    **record
                )
            )

        motor_ports = {
            int(record["hub_port"])
            for record in discovered.values()
            if int(record["serial"]) == VINT_HUB_SERIAL
            and "BLDC" in str(record["channel_class"]).upper()
        }
        expected_ports = {config.hub_port for config in MOTOR_CONFIGS}
        print(f"BLDC motor ports found: {sorted(motor_ports)}")
        print(f"BLDC motor ports missing: {sorted(expected_ports - motor_ports)}")

        print("BLDC simultaneous zero-velocity open probe:")
        opened_ports: Set[int] = set()
        probe_channels: Dict[int, object] = {}
        for config in MOTOR_CONFIGS:
            channel = BLDCMotor()
            try:
                channel.setDeviceSerialNumber(VINT_HUB_SERIAL)
                channel.setHubPort(config.hub_port)
                channel.setChannel(config.channel)
                channel.setIsHubPortDevice(False)
                channel.open()
                probe_channels[config.hub_port] = channel
            except Exception as exc:
                print(f"  port={config.hub_port} {config.name}: FAILED: {exc}")

        probe_deadline = time.monotonic() + 10.0
        while time.monotonic() < probe_deadline:
            if all(channel.getAttached() for channel in probe_channels.values()):
                break
            time.sleep(0.05)

        for config in MOTOR_CONFIGS:
            channel = probe_channels.get(config.hub_port)
            if channel is None:
                continue
            try:
                if channel.getAttached():
                    channel.setTargetVelocity(0.0)
                    opened_ports.add(config.hub_port)
                    details = f"sku={channel.getDeviceSKU()}"
                    try:
                        details += (
                            f" inductance={channel.getInductance():.9f} H"
                        )
                    except Exception:
                        details += " inductance=unsupported"
                    print(
                        f"  port={config.hub_port} {config.name}: OPEN "
                        f"{details}"
                    )
                else:
                    print(
                        f"  port={config.hub_port} {config.name}: "
                        "FAILED: attachment timed out"
                    )
            except Exception as exc:
                print(f"  port={config.hub_port} {config.name}: FAILED: {exc}")

        for channel in probe_channels.values():
            try:
                channel.setTargetVelocity(0.0)
            except Exception:
                pass
            try:
                channel.close()
            except Exception:
                pass

        print(f"BLDC ports opened: {sorted(opened_ports)}")
        print(f"BLDC ports failed: {sorted(expected_ports - opened_ports)}")
        return 0 if opened_ports == expected_ports else 2
    finally:
        if manager_open:
            try:
                manager.close()
            except Exception:
                pass
        relays.cleanup()


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--list-controllers",
        action="store_true",
        help="list input devices and the matching controller profile, if any",
    )
    parser.add_argument(
        "--monitor-controller",
        action="store_true",
        help="show mapped joystick values without initializing rover hardware",
    )
    parser.add_argument(
        "--diagnose-hardware",
        action="store_true",
        help="enumerate Phidgets and probe BLDC channels at zero velocity",
    )
    parser.add_argument(
        "--diagnostic-seconds",
        type=float,
        default=5.0,
        help="Phidgets enumeration time for --diagnose-hardware (default: 5)",
    )
    parser.add_argument(
        "--verbose", action="store_true", help="enable debug logging"
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    configure_logging(args.verbose)

    if args.list_controllers:
        finder = GamepadFinder()
        for (
            path,
            name,
            profile_name,
            missing_axes,
            missing_keys,
        ) in finder.list_compatible():
            status = (
                f"compatible: {profile_name}"
                if profile_name is not None
                else "not compatible"
            )
            print(f"{path}: {name} ({status})")
            if profile_name is None:
                if missing_axes:
                    print(f"  missing axes: {', '.join(missing_axes)}")
                if missing_keys:
                    print(f"  missing buttons: {', '.join(missing_keys)}")
        return 0
    if args.monitor_controller:
        return monitor_controller()
    if args.diagnose_hardware:
        return diagnose_hardware(max(0.5, args.diagnostic_seconds))

    rover = RoverExpress()
    try:
        return rover.run()
    except Exception:
        LOG.exception("Fatal rover express error")
        rover.cleanup()
        return 1


if __name__ == "__main__":
    sys.exit(main())
