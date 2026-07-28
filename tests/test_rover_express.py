import threading
import unittest

import rover_express as rover


class AxisTests(unittest.TestCase):
    def test_capability_codes_accepts_evdev_absinfo_pairs(self):
        entries = [(1, object()), (3, object()), 5]
        self.assertEqual(rover.capability_codes(entries), {1, 3, 5})

    def test_relay_polarity_matches_measured_active_high_hardware(self):
        self.assertTrue(rover.relay_is_high(enabled=True))
        self.assertFalse(rover.relay_is_high(enabled=False))
        self.assertFalse(rover.relay_is_high(enabled=True, active_low=True))

    def test_normalize_axis(self):
        self.assertEqual(rover.normalize_axis(0, 0, 255), -1.0)
        self.assertEqual(rover.normalize_axis(255, 0, 255), 1.0)
        self.assertAlmostEqual(rover.normalize_axis(127, 0, 254), 0.0)

    def test_invalid_axis_range_returns_zero(self):
        self.assertEqual(rover.normalize_axis(10, 10, 10), 0.0)

    def test_deadzone_removes_small_input_and_preserves_full_scale(self):
        self.assertEqual(rover.apply_deadzone(0.05, 0.08), 0.0)
        self.assertEqual(rover.apply_deadzone(-0.08, 0.08), 0.0)
        self.assertEqual(rover.apply_deadzone(1.0, 0.08), 1.0)
        self.assertEqual(rover.apply_deadzone(-1.0, 0.08), -1.0)

    def test_gamepad_uses_abs_z_for_steering_and_l2_r2_button_events(self):
        class FakeEcodes:
            ABS_Y = 1
            ABS_Z = 2
            BTN_TL = 3
            BTN_TR = 4

        class FakeAxisInfo:
            min = 0
            max = 255

        gamepad = rover.Gamepad.__new__(rover.Gamepad)
        gamepad.ecodes = FakeEcodes()
        gamepad.axis_info = {
            FakeEcodes.ABS_Y: FakeAxisInfo(),
            FakeEcodes.ABS_Z: FakeAxisInfo(),
        }
        gamepad.axis_values = {
            FakeEcodes.ABS_Y: 0,
            FakeEcodes.ABS_Z: 255,
        }
        gamepad.pressed_keys = {FakeEcodes.BTN_TL, FakeEcodes.BTN_TR}
        gamepad.profile = rover.PS4_CONTROLLER_PROFILE

        self.assertEqual(gamepad.throttle, 1.0)
        self.assertEqual(gamepad.steering, 1.0)
        self.assertTrue(gamepad.deadman)
        self.assertTrue(gamepad.turbo)

    def test_f310_uses_abs_rx_for_steering_and_analog_trigger_axes(self):
        class FakeEcodes:
            ABS_Y = 1
            ABS_RX = 2
            ABS_Z = 3
            ABS_RZ = 4

        class FakeAxisInfo:
            min = 0
            max = 255

        gamepad = rover.Gamepad.__new__(rover.Gamepad)
        gamepad.ecodes = FakeEcodes()
        gamepad.profile = rover.F310_CONTROLLER_PROFILE
        gamepad.axis_info = {
            FakeEcodes.ABS_Y: FakeAxisInfo(),
            FakeEcodes.ABS_RX: FakeAxisInfo(),
            FakeEcodes.ABS_Z: FakeAxisInfo(),
            FakeEcodes.ABS_RZ: FakeAxisInfo(),
        }
        gamepad.axis_values = {
            FakeEcodes.ABS_Y: 0,
            FakeEcodes.ABS_RX: 255,
            FakeEcodes.ABS_Z: 255,
            FakeEcodes.ABS_RZ: 255,
        }
        gamepad.pressed_keys = set()

        self.assertEqual(gamepad.throttle, 1.0)
        self.assertEqual(gamepad.steering, 1.0)
        self.assertTrue(gamepad.deadman)
        self.assertTrue(gamepad.turbo)

    def test_f310_analog_triggers_use_threshold(self):
        class FakeEcodes:
            ABS_Y = 1
            ABS_RX = 2
            ABS_Z = 3
            ABS_RZ = 4

        class FakeAxisInfo:
            min = 0
            max = 255
            value = 0

        gamepad = rover.Gamepad.__new__(rover.Gamepad)
        gamepad.ecodes = FakeEcodes()
        gamepad.profile = rover.F310_CONTROLLER_PROFILE
        gamepad.axis_info = {
            FakeEcodes.ABS_Z: FakeAxisInfo(),
            FakeEcodes.ABS_RZ: FakeAxisInfo(),
        }
        gamepad.axis_values = {
            FakeEcodes.ABS_Z: 126,
            FakeEcodes.ABS_RZ: 128,
        }
        gamepad.pressed_keys = set()

        self.assertFalse(gamepad.deadman)
        self.assertTrue(gamepad.turbo)

    def test_finder_selects_named_f310_profile(self):
        class FakeEcodes:
            EV_ABS = 1
            EV_KEY = 2
            ABS_Y = 10
            ABS_Z = 11
            ABS_RX = 12
            ABS_RZ = 13
            BTN_SELECT = 20
            BTN_START = 21
            BTN_TL = 22
            BTN_TR = 23
            BTN_TL2 = 24
            BTN_TR2 = 25
            ABS = {}
            BTN = {}
            KEY = {}

        class FakeDevice:
            name = "Logitech Gamepad F310"

            def capabilities(self):
                return {
                    FakeEcodes.EV_ABS: [
                        FakeEcodes.ABS_Y,
                        FakeEcodes.ABS_Z,
                        FakeEcodes.ABS_RX,
                        FakeEcodes.ABS_RZ,
                    ],
                    FakeEcodes.EV_KEY: [
                        FakeEcodes.BTN_SELECT,
                        FakeEcodes.BTN_START,
                        FakeEcodes.BTN_TL,
                        FakeEcodes.BTN_TR,
                    ],
                }

        finder = rover.GamepadFinder.__new__(rover.GamepadFinder)
        finder.ecodes = FakeEcodes()

        profile, missing_axes, missing_keys = finder._matching_profile(
            FakeDevice()
        )

        self.assertEqual(profile, rover.F310_CONTROLLER_PROFILE)
        self.assertEqual(missing_axes, [])
        self.assertEqual(missing_keys, [])

    def test_finder_selects_logitech_directinput_profile(self):
        class FakeEcodes:
            EV_ABS = 1
            EV_KEY = 2
            ABS_Y = 10
            ABS_Z = 11
            BTN_BASE = 20
            BTN_BASE2 = 21
            BTN_BASE3 = 22
            BTN_BASE4 = 23
            ABS = {}
            BTN = {}
            KEY = {}

        class FakeDevice:
            name = "Logitech Logitech Dual Action"

            def capabilities(self):
                return {
                    FakeEcodes.EV_ABS: [
                        FakeEcodes.ABS_Y,
                        FakeEcodes.ABS_Z,
                    ],
                    FakeEcodes.EV_KEY: [
                        FakeEcodes.BTN_BASE,
                        FakeEcodes.BTN_BASE2,
                        FakeEcodes.BTN_BASE3,
                        FakeEcodes.BTN_BASE4,
                    ],
                }

        finder = rover.GamepadFinder.__new__(rover.GamepadFinder)
        finder.ecodes = FakeEcodes()

        profile, missing_axes, missing_keys = finder._matching_profile(
            FakeDevice()
        )

        self.assertEqual(profile, rover.LOGITECH_DIRECTINPUT_PROFILE)
        self.assertEqual(missing_axes, [])
        self.assertEqual(missing_keys, [])

    def test_logitech_directinput_initializes_stale_axes_at_center(self):
        class FakeEcodes:
            ABS_Y = 1
            ABS_Z = 2

        class FakeAxisInfo:
            min = 0
            max = 255
            value = 0

        class FakeDevice:
            fd = -1
            name = "Logitech Logitech Dual Action"
            path = "/dev/input/event-test"

            def absinfo(self, _code):
                return FakeAxisInfo()

            def active_keys(self):
                return []

        gamepad = rover.Gamepad.__new__(rover.Gamepad)
        gamepad.device = FakeDevice()
        gamepad.ecodes = FakeEcodes()
        gamepad.profile = rover.LOGITECH_DIRECTINPUT_PROFILE
        gamepad.axis_values = {}
        gamepad.axis_info = {}
        gamepad.pressed_keys = set()

        gamepad._refresh_state()

        self.assertAlmostEqual(gamepad.throttle, 0.0, places=2)
        self.assertAlmostEqual(gamepad.steering, 0.0, places=2)


class MixingTests(unittest.TestCase):
    def test_steering_expo_softens_small_inputs(self):
        shaped = rover.shape_steering(0.25)
        linear = 0.25 * rover.STEERING_LIMIT
        self.assertGreater(shaped, 0.0)
        self.assertLess(shaped, linear)
        self.assertAlmostEqual(
            rover.shape_steering(-1.0),
            -rover.STEERING_LIMIT,
        )

    def test_l2_is_the_only_movement_gate(self):
        self.assertEqual(
            rover.drive_commands(1.0, 0.0, deadman=False, turbo=False),
            (0.0, 0.0),
        )
        self.assertEqual(
            rover.drive_commands(1.0, 0.0, deadman=True, turbo=False),
            (0.75, 0.75),
        )

    def test_r2_turbo_applies_immediately_while_l2_is_held(self):
        self.assertEqual(
            rover.drive_commands(1.0, 0.0, deadman=True, turbo=True),
            (1.0, 1.0),
        )

    def test_in_place_turn_is_limited_in_normal_and_turbo_modes(self):
        expected = (rover.PIVOT_SPEED_LIMIT, -rover.PIVOT_SPEED_LIMIT)
        self.assertEqual(
            rover.drive_commands(0.0, 1.0, deadman=True, turbo=False),
            expected,
        )
        self.assertEqual(
            rover.drive_commands(0.0, 1.0, deadman=True, turbo=True),
            expected,
        )

    def test_moving_curve_does_not_reverse_inside_wheels(self):
        left, right = rover.drive_commands(
            0.2,
            1.0,
            deadman=True,
            turbo=False,
        )
        self.assertGreater(left, 0.0)
        self.assertEqual(right, 0.0)

        left, right = rover.drive_commands(
            -0.2,
            -1.0,
            deadman=True,
            turbo=False,
        )
        self.assertLess(left, 0.0)
        self.assertEqual(right, 0.0)

    def test_straight_drive_uses_normal_limit(self):
        left, right = rover.mix_differential_drive(1.0, 0.0, 0.75)
        self.assertEqual((left, right), (0.75, 0.75))

    def test_spin_in_place(self):
        left, right = rover.mix_differential_drive(0.0, 1.0, 1.0)
        self.assertEqual((left, right), (1.0, -1.0))

    def test_combined_input_is_normalized_before_speed_limit(self):
        left, right = rover.mix_differential_drive(1.0, 1.0, 0.75)
        self.assertEqual(left, 0.75)
        self.assertEqual(right, 0.0)

    def test_speed_limit_is_clamped(self):
        left, right = rover.mix_differential_drive(1.0, 0.0, 2.0)
        self.assertEqual((left, right), (1.0, 1.0))

    def test_axle_weighting_preserves_straight_throttle(self):
        for position in ("front", "middle", "rear"):
            self.assertEqual(
                rover.axle_weighted_command(position, "left", 0.5, 0.5),
                0.5,
            )
            self.assertEqual(
                rover.axle_weighted_command(position, "right", 0.5, 0.5),
                0.5,
            )

    def test_axle_weighting_reduces_middle_steering_only(self):
        front_left = rover.axle_weighted_command("front", "left", 0.4, -0.4)
        middle_left = rover.axle_weighted_command("middle", "left", 0.4, -0.4)
        rear_right = rover.axle_weighted_command("rear", "right", 0.4, -0.4)
        middle_right = rover.axle_weighted_command("middle", "right", 0.4, -0.4)

        self.assertEqual(front_left, 0.4)
        self.assertAlmostEqual(middle_left, 0.4 * rover.MIDDLE_STEERING_SCALE)
        self.assertEqual(rear_right, -0.4)
        self.assertAlmostEqual(middle_right, -0.4 * rover.MIDDLE_STEERING_SCALE)


class TopologyTests(unittest.TestCase):
    def config(self, name):
        return next(motor for motor in rover.MOTOR_CONFIGS if motor.name == name)

    def test_two_motor_cross_side_topology_is_valid(self):
        motors = [self.config("front_left"), self.config("rear_right")]
        self.assertTrue(rover.valid_motor_topology(motors))

    def test_three_and_five_motor_topologies_are_valid(self):
        three = [
            self.config("front_left"),
            self.config("middle_left"),
            self.config("rear_right"),
        ]
        five = list(rover.MOTOR_CONFIGS[:-1])
        self.assertTrue(rover.valid_motor_topology(three))
        self.assertTrue(rover.valid_motor_topology(five))

    def test_any_number_on_only_one_side_is_invalid(self):
        left_only = [
            motor for motor in rover.MOTOR_CONFIGS if motor.side == "left"
        ]
        self.assertFalse(rover.valid_motor_topology(left_only))
        self.assertFalse(rover.valid_motor_topology([]))

    def test_confirmed_hardware_mapping(self):
        ports = {motor.hub_port: motor for motor in rover.MOTOR_CONFIGS}
        self.assertEqual(ports[0].direction_sign, -1.0)
        self.assertEqual(ports[1].direction_sign, -1.0)
        self.assertEqual(ports[2].direction_sign, -1.0)
        self.assertEqual(ports[3].direction_sign, 1.0)
        self.assertEqual(ports[4].direction_sign, 1.0)
        self.assertEqual(ports[5].direction_sign, 1.0)


class SafetyStateTests(unittest.TestCase):
    def test_jetson_model_override_respects_existing_value(self):
        previous = rover.os.environ.get("JETSON_MODEL_NAME")
        rover.os.environ["JETSON_MODEL_NAME"] = "EXISTING_MODEL"
        try:
            self.assertEqual(
                rover.configure_jetson_model_override(), "EXISTING_MODEL"
            )
        finally:
            if previous is None:
                rover.os.environ.pop("JETSON_MODEL_NAME", None)
            else:
                rover.os.environ["JETSON_MODEL_NAME"] = previous

    def test_exit_chord_requires_continuous_hold(self):
        chord = rover.HoldChord(2.0)
        self.assertFalse(chord.update(True, 10.0))
        self.assertFalse(chord.update(True, 11.9))
        self.assertTrue(chord.update(True, 12.0))
        self.assertFalse(chord.update(False, 12.1))
        self.assertFalse(chord.update(True, 20.0))

    def test_drive_slew_limiter_controls_rate_and_resets_immediately(self):
        limiter = rover.DriveSlewLimiter(rate=1.5)
        left, right = limiter.update(0.75, -0.75, 0.1)
        self.assertAlmostEqual(left, 0.15)
        self.assertAlmostEqual(right, -0.15)
        left, right = limiter.update(0.75, -0.75, 0.1)
        self.assertAlmostEqual(left, 0.3)
        self.assertAlmostEqual(right, -0.3)
        self.assertEqual(limiter.reset(), (0.0, 0.0))

    def test_drive_slew_limiter_does_not_overshoot(self):
        limiter = rover.DriveSlewLimiter(rate=1.5)
        self.assertEqual(limiter.update(0.1, -0.1, 1.0), (0.1, -0.1))


class FakeChannel:
    def __init__(self):
        self.velocities = []
        self.braking = []
        self.failsafe_resets = 0

    def setTargetVelocity(self, value):
        self.velocities.append(value)

    def setTargetBrakingStrength(self, value):
        self.braking.append(value)

    def resetFailsafe(self):
        self.failsafe_resets += 1

    def getAttached(self):
        return True


class MotorCommandTests(unittest.TestCase):
    def manager_with(self, *configs):
        manager = rover.MotorManager.__new__(rover.MotorManager)
        manager.attached = {
            config.name: rover.AttachedMotor(config, FakeChannel())
            for config in configs
        }
        manager._failed_names = set()
        manager._failure_lock = threading.Lock()
        return manager

    def test_commands_apply_confirmed_side_direction_signs(self):
        left = rover.MOTOR_CONFIGS[0]
        right = rover.MOTOR_CONFIGS[3]
        manager = self.manager_with(left, right)

        self.assertEqual(manager.command(0.5, 0.25), [])
        self.assertEqual(manager.attached[left.name].channel.velocities, [-0.5])
        self.assertEqual(manager.attached[right.name].channel.velocities, [0.25])

    def test_zero_command_restores_full_braking_after_middle_axle_coast(self):
        middle_left = rover.MOTOR_CONFIGS[1]
        manager = self.manager_with(*rover.MOTOR_CONFIGS)
        attached = manager.attached[middle_left.name]

        self.assertEqual(manager.command(0.5, 0.25), [])
        self.assertEqual(
            attached.channel.braking,
            [rover.DRIVE_COAST_BRAKING_STRENGTH],
        )

        self.assertEqual(manager.command(0.0, 0.0), [])
        self.assertEqual(
            attached.channel.braking,
            [
                rover.DRIVE_COAST_BRAKING_STRENGTH,
                rover.TARGET_BRAKING_STRENGTH,
            ],
        )
        self.assertEqual(attached.channel.velocities[-1], 0.0)

    def test_axle_distribution_is_disabled_without_both_middle_motors(self):
        front_left = rover.MOTOR_CONFIGS[0]
        rear_right = rover.MOTOR_CONFIGS[3]
        manager = self.manager_with(front_left, rear_right)

        self.assertEqual(manager.command(0.75, 0.0), [])
        left = manager.attached[front_left.name]
        right = manager.attached[rear_right.name]
        self.assertEqual(left.channel.velocities, [-0.75])
        self.assertEqual(right.channel.velocities, [0.0])
        self.assertEqual(
            right.channel.braking,
            [rover.TARGET_BRAKING_STRENGTH],
        )

    def test_stop_enables_braking_and_zero_velocity(self):
        left = rover.MOTOR_CONFIGS[0]
        manager = self.manager_with(left)

        self.assertEqual(manager.stop_once(), [])
        channel = manager.attached[left.name].channel
        self.assertEqual(channel.braking, [rover.TARGET_BRAKING_STRENGTH])
        self.assertEqual(channel.velocities, [0.0])

    def test_middle_wheels_get_lower_steering_command_when_pair_is_attached(self):
        manager = self.manager_with(*rover.MOTOR_CONFIGS)

        self.assertEqual(manager.command(0.4, -0.4), [])

        front_left = manager.attached["front_left"].channel.velocities[-1]
        middle_left = manager.attached["middle_left"].channel.velocities[-1]
        rear_left = manager.attached["rear_left"].channel.velocities[-1]
        rear_right = manager.attached["rear_right"].channel.velocities[-1]
        middle_right = manager.attached["middle_right"].channel.velocities[-1]
        front_right = manager.attached["front_right"].channel.velocities[-1]

        self.assertGreater(abs(front_left), abs(middle_left))
        self.assertGreater(abs(rear_left), abs(middle_left))
        self.assertGreater(abs(rear_right), abs(middle_right))
        self.assertGreater(abs(front_right), abs(middle_right))
        self.assertAlmostEqual(abs(middle_left), 0.4 * rover.MIDDLE_STEERING_SCALE)
        self.assertAlmostEqual(abs(middle_right), 0.4 * rover.MIDDLE_STEERING_SCALE)


if __name__ == "__main__":
    unittest.main()
