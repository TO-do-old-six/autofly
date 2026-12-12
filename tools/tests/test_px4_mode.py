#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PX4 模式解码单元测试（不需要 ROS / 硬件 / pymavlink）
===================================================

运行::

    python3 -m unittest discover -s tools/tests -v
    # 或
    python3 tools/tests/test_px4_mode.py
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import px4_mode  # noqa: E402


class TestPx4ModeDecode(unittest.TestCase):
    # 这些常量来自 PX4-Autopilot/msg/px4_custom_mode.h
    #   custom_mode = (main_mode << 16) | (sub_mode << 24)
    MANUAL = 0x00010000
    ALTCTL = 0x00020000
    POSCTL = 0x00030000
    ACRO = 0x00050000
    OFFBOARD = 0x00060000
    STABILIZED = 0x00070000
    RATTITUDE = 0x00080000
    AUTO_MISSION = 0x04040000
    AUTO_LAND = 0x06040000
    AUTO_TAKEOFF = 0x02040000
    AUTO_RTL = 0x05040000

    def test_main_modes(self):
        cases = {
            self.MANUAL: "MANUAL",
            self.ALTCTL: "ALTCTL",
            self.POSCTL: "POSCTL",
            self.ACRO: "ACRO",
            self.OFFBOARD: "OFFBOARD",
            self.STABILIZED: "STABILIZED",
            self.RATTITUDE: "RATTITUDE",
        }
        for raw, expected in cases.items():
            self.assertEqual(px4_mode.mode_name(raw), expected,
                             "custom_mode=0x%X 应解析为 %s" % (raw, expected))

    def test_auto_sub_modes(self):
        self.assertEqual(px4_mode.mode_name(self.AUTO_MISSION), "AUTO.MISSION")
        self.assertEqual(px4_mode.mode_name(self.AUTO_LAND), "AUTO.LAND")
        self.assertEqual(px4_mode.mode_name(self.AUTO_TAKEOFF), "AUTO.TAKEOFF")
        self.assertEqual(px4_mode.mode_name(self.AUTO_RTL), "AUTO.RTL")

    def test_offboard(self):
        self.assertTrue(px4_mode.is_offboard(self.OFFBOARD))
        for raw in (self.MANUAL, self.POSCTL, self.AUTO_MISSION, self.AUTO_LAND):
            self.assertFalse(px4_mode.is_offboard(raw))

    def test_legacy_bug_is_caught(self):
        """回归测试：原 test.py 把 custom_mode 当成 0~13 查表，永远认不出 OFFBOARD。

        在那种错误实现里 custom_mode==6 会被当成 OFFBOARD；而 PX4 真实值是
        0x60000=393216。这里确认即便收到 6 也不会被误判为 OFFBOARD。
        """
        self.assertFalse(px4_mode.is_offboard(6))
        self.assertFalse(px4_mode.is_offboard(7))
        self.assertEqual(px4_mode.decode(6)[0], "UNKNOWN(0)")
        self.assertTrue(px4_mode.is_offboard(393216))

    def test_encode_round_trip(self):
        for main, sub in (("MANUAL", None), ("POSCTL", None), ("OFFBOARD", None),
                          ("AUTO", "MISSION"), ("AUTO", "LAND")):
            raw = px4_mode.encode(main, sub)
            expected = main if sub is None else "%s.%s" % (main, sub)
            self.assertEqual(px4_mode.mode_name(raw), expected)

    def test_encode_matches_known_values(self):
        self.assertEqual(px4_mode.encode("OFFBOARD"), self.OFFBOARD)
        self.assertEqual(px4_mode.encode("POSCTL"), self.POSCTL)
        self.assertEqual(px4_mode.encode("AUTO", "MISSION"), self.AUTO_MISSION)
        self.assertEqual(px4_mode.encode("AUTO", "LAND"), self.AUTO_LAND)

    def test_unknown_mode_is_reported(self):
        name, sub = px4_mode.decode(0x7F0000)   # main_mode = 127
        self.assertTrue(name.startswith("UNKNOWN"))
        self.assertIsNone(sub)

    def test_explain(self):
        self.assertEqual(px4_mode.explain(self.OFFBOARD), "main=OFFBOARD(6)")
        self.assertEqual(px4_mode.explain(self.AUTO_MISSION),
                         "main=AUTO(4) sub=MISSION")


if __name__ == "__main__":
    unittest.main(verbosity=2)
