#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PX4 模拟器（假的飞控）—— 用于在没有飞机的条件下跑通/验证 Offboard 链路
=====================================================================

它通过 MAVLink 扮演一架 PX4：

* 周期发送 HEARTBEAT（默认 POSCTL）
* 记录是否持续收到地面站发来的 set_position_target_local_ned 与 GCS 心跳
* 条件满足后像真机一样切换到 OFFBOARD（custom_mode = 0x60000）

这样 ``scripts/check_offboard.py`` 就能在没有硬件的情况下被真正执行一遍，
验证「电脑持续发 setpoint → 飞控进入 OFFBOARD」这条逻辑是否成立。

用法::

    # 终端 1：起一个假飞控，监听 127.0.0.1:14555
    python3 tools/sim_px4.py --endpoint udpin:127.0.0.1:14555

    # 终端 2：用仓库里的检查脚本连上去
    python3 scripts/check_offboard.py --conn udpout:127.0.0.1:14555

参数 ``--never-offboard`` 让模拟器永远不进入 OFFBOARD，可用于反向验证
「脚本不会误报成功」。
"""

import argparse
import os
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:  # pragma: no cover
    sys.stderr.write("需要 pymavlink:  pip install pymavlink\n")
    raise

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import px4_mode  # noqa: E402

SYSID = 1          # 模拟飞控的系统 ID（与真机 PX4 默认一致）
COMPID = 1


def log(fmt, *args):
    sys.stdout.write("[SIM %s] %s\n" % (time.strftime("%H:%M:%S"), (fmt % args) if args else fmt))
    sys.stdout.flush()


def main(argv=None):
    ap = argparse.ArgumentParser(description="PX4 MAVLink 模拟器")
    ap.add_argument("--endpoint", default="udpin:127.0.0.1:14555",
                    help="监听端点，默认 udpin:127.0.0.1:14555")
    ap.add_argument("--start-mode", default="POSCTL", help="初始模式（默认 POSCTL）")
    ap.add_argument("--setpoint-hz", type=float, default=5.0,
                    help="判定 offboard 所需的最低 setpoint 频率")
    ap.add_argument("--hold-time", type=float, default=1.5,
                    help="连续收到 setpoint 多久后切 OFFBOARD（秒）")
    ap.add_argument("--duration", type=float, default=0.0, help="运行时长(秒)，0=一直运行")
    ap.add_argument("--never-offboard", action="store_true",
                    help="永不切 OFFBOARD（反向测试用）")
    ap.add_argument("--quiet", action="store_true", help="只输出状态变化")
    args = ap.parse_args(argv)

    master = mavutil.mavlink_connection(args.endpoint, source_system=SYSID, source_component=COMPID)
    mode = px4_mode.encode(args.start_mode)
    log("已监听 %s，初始模式 %s (custom_mode=%d/0x%X)",
        args.endpoint, px4_mode.mode_name(mode), mode, mode)

    t_begin = time.time()
    t_last_hb = 0.0
    t_last_setpoint = 0.0
    t_streak_start = None
    setpoint_count = 0
    gcs_seen = False
    switched = False

    try:
        while True:
            now = time.time()
            if args.duration and (now - t_begin) > args.duration:
                log("达到运行时长，退出。共收到 %d 条 setpoint", setpoint_count)
                return 0

            msg = master.recv_match(blocking=True, timeout=0.05)
            if msg is not None:
                mtype = msg.get_type()
                if msg.get_srcSystem() == SYSID:
                    pass                      # 自己发的回环，忽略
                elif mtype == "HEARTBEAT":
                    if not gcs_seen:
                        gcs_seen = True
                        log("收到地面站心跳 (sysid=%d)", msg.get_srcSystem())
                elif mtype == "SET_POSITION_TARGET_LOCAL_NED":
                    setpoint_count += 1
                    t_last_setpoint = now
                    if t_streak_start is None:
                        t_streak_start = now
                        if not args.quiet:
                            log("开始收到 setpoint 流 ...")
                elif mtype in ("COMMAND_LONG", "COMMAND_INT"):
                    command = getattr(msg, "command", None)
                    if command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                        armed = getattr(msg, "param1", 0) >= 0.5
                        log("收到解锁/上锁指令: %s", "ARM" if armed else "DISARM")
                        master.mav.command_ack_send(command, mavutil.mavlink.MAV_RESULT_ACCEPTED)

            # ---- 1Hz 心跳 ----
            if now - t_last_hb >= 0.5:
                t_last_hb = now
                master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_QUADROTOR,
                    mavutil.mavlink.MAV_AUTOPILOT_PX4,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    | mavutil.mavlink.MAV_MODE_FLAG_STABILIZE_ENABLED,
                    mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )

            # ---- setpoint 流中断则重新计时 ----
            if t_streak_start is not None and (now - t_last_setpoint) > 1.0:
                if not args.quiet:
                    log("setpoint 流中断，重置计时")
                t_streak_start = None

            # ---- 满足条件 -> 像真机一样切 OFFBOARD ----
            if (not switched and not args.never_offboard and gcs_seen
                    and t_streak_start is not None
                    and (now - t_streak_start) >= args.hold_time
                    and (now - t_last_setpoint) < (1.0 / max(args.setpoint_hz, 0.1)) * 3):
                switched = True
                mode = px4_mode.encode("OFFBOARD")
                log("条件满足(setpoint %d 条/持续 %.1fs)，模式切换到 OFFBOARD (custom_mode=%d/0x%X)",
                    setpoint_count, now - t_streak_start, mode, mode)

    except KeyboardInterrupt:
        log("收到中断，退出")
        return 0


if __name__ == "__main__":
    sys.exit(main())
