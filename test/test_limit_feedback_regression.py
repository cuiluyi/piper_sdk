import struct
import unittest

import can

from piper_sdk.interface.piper_interface_v2 import C_PiperInterface_V2
from piper_sdk.interface.piper_interface_v3 import C_PiperInterface_V3


def _frame(arbitration_id, data, timestamp=123.0):
    msg = can.Message(arbitration_id=arbitration_id, data=data, is_extended_id=False)
    msg.timestamp = timestamp
    return msg


def _limit_frame(motor_num, min_angle, max_angle, max_joint_spd=0, timestamp=123.0):
    data = struct.pack(">BhhH", motor_num, max_angle, min_angle, max_joint_spd) + b"\x00"
    return _frame(0x473, data, timestamp)


def _acc_frame(motor_num, max_joint_acc, timestamp=123.0):
    data = struct.pack(">Bh", motor_num, max_joint_acc) + b"\x00" * 5
    return _frame(0x47C, data, timestamp)


class AllMotorAngleLimitMaxSpdFeedbackTests(unittest.TestCase):
    LIMITS = {
        1: (-1500, 1500, 100),
        2: (0, 1800, 200),
        3: (-1700, 0, 300),
        4: (-1000, 1000, 400),
        5: (-700, 700, 500),
        6: (-1700, 1700, 600),
    }

    def _assert_limits(self, interface, expected, timestamp=123.0):
        feedback = interface.GetAllMotorAngleLimitMaxSpd()
        self.assertEqual(feedback.time_stamp, timestamp)
        motors = feedback.all_motor_angle_limit_max_spd.motor
        for motor_num, (min_angle, max_angle, max_spd) in expected.items():
            motor = motors[motor_num]
            self.assertEqual(motor.motor_num, motor_num)
            self.assertEqual(motor.min_angle_limit, min_angle)
            self.assertEqual(motor.max_angle_limit, max_angle)
            self.assertEqual(motor.max_joint_spd, max_spd)
        self.assertEqual(len({id(motors[i]) for i in range(1, 7)}), 6)

    def _exercise(self, interface):
        for motor_num, (min_angle, max_angle, max_spd) in self.LIMITS.items():
            interface.ParseCANFrame(
                _limit_frame(motor_num, min_angle, max_angle, max_spd)
            )
        self._assert_limits(interface, self.LIMITS)

        # A later reply for one motor must not rewrite the other cached entries.
        interface.ParseCANFrame(_limit_frame(1, -1400, 1400, 111, timestamp=124.0))
        updated = dict(self.LIMITS)
        updated[1] = (-1400, 1400, 111)
        self._assert_limits(interface, updated, timestamp=124.0)

    def test_v2_all_motor_limits_do_not_alias_reused_message(self):
        interface = C_PiperInterface_V2("test-all-motor-limits-v2", can_auto_init=False)
        self._exercise(interface)

    def test_v3_all_motor_limits_do_not_alias_reused_message(self):
        interface = C_PiperInterface_V3("test-all-motor-limits-v3", can_auto_init=False)
        self._exercise(interface)


class AllMotorMaxAccLimitFeedbackTests(unittest.TestCase):
    ACC = {1: 10, 2: 20, 3: 30, 4: 40, 5: 50, 6: 60}

    def _exercise(self, interface):
        for motor_num, acc in self.ACC.items():
            interface.ParseCANFrame(_acc_frame(motor_num, acc))
        feedback = interface.GetAllMotorMaxAccLimit()
        self.assertEqual(feedback.time_stamp, 123.0)
        motors = feedback.all_motor_max_acc_limit.motor
        for motor_num, acc in self.ACC.items():
            self.assertEqual(motors[motor_num].joint_motor_num, motor_num)
            self.assertEqual(motors[motor_num].max_joint_acc, acc)
        self.assertEqual(len({id(motors[i]) for i in range(1, 7)}), 6)

        interface.ParseCANFrame(_acc_frame(2, 222, timestamp=124.0))
        feedback = interface.GetAllMotorMaxAccLimit()
        self.assertEqual(feedback.time_stamp, 124.0)
        motors = feedback.all_motor_max_acc_limit.motor
        self.assertEqual(motors[2].max_joint_acc, 222)
        for motor_num in (1, 3, 4, 5, 6):
            self.assertEqual(motors[motor_num].max_joint_acc, self.ACC[motor_num])

    def test_v2_all_motor_acc_limits_do_not_alias_reused_message(self):
        interface = C_PiperInterface_V2("test-all-motor-acc-v2", can_auto_init=False)
        self._exercise(interface)

    def test_v3_all_motor_acc_limits_do_not_alias_reused_message(self):
        interface = C_PiperInterface_V3("test-all-motor-acc-v3", can_auto_init=False)
        self._exercise(interface)


if __name__ == "__main__":
    unittest.main()
