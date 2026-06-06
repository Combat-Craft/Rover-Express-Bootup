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

        self.assertEqual(gamepad.throttle, 1.0)
        self.assertEqual(gamepad.steering, 1.0)
        self.assertTrue(gamepad.deadman)
        self.assertTrue(gamepad.turbo)


class MixingTests(unittest.TestCase):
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
        right = rover.MOTOR_CONFIGS[-1]
        manager = self.manager_with(left, right)

        self.assertEqual(manager.command(0.5, 0.25), [])
        self.assertEqual(manager.attached[left.name].channel.velocities, [-0.5])
        self.assertEqual(manager.attached[right.name].channel.velocities, [0.25])

    def test_stop_enables_braking_and_zero_velocity(self):
        left = rover.MOTOR_CONFIGS[0]
        manager = self.manager_with(left)

        self.assertEqual(manager.stop_once(), [])
        channel = manager.attached[left.name].channel
        self.assertEqual(channel.braking, [rover.TARGET_BRAKING_STRENGTH])
        self.assertEqual(channel.velocities, [0.0])


if __name__ == "__main__":
    unittest.main()
