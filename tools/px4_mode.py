#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PX4 自定义模式(custom_mode) 解码 —— 纯标准库实现
=================================================

MAVLink 的 HEARTBEAT.custom_mode 在 PX4 上不是 0~13 的连续编号，而是
按 PX4 的 ``px4_custom_mode`` 联合体打包的：

    bits  0-15 : reserved
    bits 16-23 : main_mode   (主模式)
    bits 24-31 : sub_mode    (AUTO 主模式下的子模式)

例如 OFFBOARD = main_mode 6 << 16 = 393216 (0x60000)，
而 AUTO.MISSION = (4 << 16) | (4 << 24) = 67371008 (0x4040000)。

参考: PX4-Autopilot/msg/px4_custom_mode.h 及 pymavlink ``interpret_px4_mode``。

注意：把 custom_mode 直接当作 0~13 的表来查（很多示例代码这么写，
包括本仓库最初版本 scripts 里的写法）**永远无法**识别出 PX4 的 OFFBOARD。
本模块提供正确实现，可脱离 ROS / 硬件在任意平台运行，便于单元测试。
"""

# 主模式（PX4 px4_custom_mode.h）
MAIN_MODES = {
    1: "MANUAL",
    2: "ALTCTL",
    3: "POSCTL",
    4: "AUTO",
    5: "ACRO",
    6: "OFFBOARD",
    7: "STABILIZED",
    8: "RATTITUDE",
}

# AUTO 主模式下的子模式
AUTO_SUB_MODES = {
    1: "READY",
    2: "TAKEOFF",
    3: "LOITER",
    4: "MISSION",
    5: "RTL",
    6: "LAND",
    7: "RTGS",
    8: "FOLLOWME",
}

MAIN_MODE_OFFBOARD = 6
MAIN_MODE_AUTO = 4


def decode(custom_mode):
    """返回 (main_mode_name, sub_mode_name)，未知时为 ("UNKNOWN", None)。"""
    custom_mode = int(custom_mode) & 0xFFFFFFFF
    main = (custom_mode & 0xFF0000) >> 16
    sub = (custom_mode & 0xFF000000) >> 24
    main_name = MAIN_MODES.get(main, "UNKNOWN(%d)" % main)
    sub_name = AUTO_SUB_MODES.get(sub) if main == MAIN_MODE_AUTO else None
    if main == MAIN_MODE_AUTO and sub not in AUTO_SUB_MODES:
        sub_name = "UNKNOWN(%d)" % sub
    return main_name, sub_name


def mode_name(custom_mode):
    """人类可读的模式名，例如 "OFFBOARD" / "AUTO.MISSION"。"""
    main_name, sub_name = decode(custom_mode)
    if sub_name:
        return "%s.%s" % (main_name, sub_name)
    return main_name


def is_offboard(custom_mode):
    """是否为 OFFBOARD（PX4 自定义主模式 6）。"""
    return decode(custom_mode)[0] == "OFFBOARD"


def encode(main_name, sub_name=None):
    """把模式名打包成 PX4 的 custom_mode 值（供模拟器/测试使用）。"""
    main = None
    for key, value in MAIN_MODES.items():
        if value == main_name.upper():
            main = key
            break
    if main is None:
        raise ValueError("未知的主模式: %r" % (main_name,))
    sub = 0
    if sub_name:
        for key, value in AUTO_SUB_MODES.items():
            if value == sub_name.upper():
                sub = key
                break
        else:
            raise ValueError("未知的 AUTO 子模式: %r" % (sub_name,))
    return ((sub & 0xFF) << 24) | ((main & 0xFF) << 16)


def explain(custom_mode):
    """返回一行诊断字符串，方便在日志里打印。"""
    main_name, sub_name = decode(custom_mode)
    if sub_name:
        return "main=%s(%d) sub=%s" % (main_name, (int(custom_mode) & 0xFF0000) >> 16, sub_name)
    return "main=%s(%d)" % (main_name, (int(custom_mode) & 0xFF0000) >> 16)


if __name__ == "__main__":  # 命令行自查
    import sys

    values = [int(a, 0) for a in sys.argv[1:]] or [
        encode("MANUAL"), encode("POSCTL"), encode("OFFBOARD"),
        encode("AUTO", "MISSION"), encode("AUTO", "LAND"), 6, 7,
    ]
    for v in values:
        print("custom_mode=%-10d 0x%08X -> %-16s (%s)"
              % (v, v, mode_name(v), explain(v)))
