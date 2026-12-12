#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offboard 链路检查脚本（原根目录 test.py 的修正版）
=================================================

作用：电脑持续向 PX4 发送位置/速度 setpoint，并实时解析飞控 HEARTBEAT 里的
模式，直到飞控进入 OFFBOARD —— 即在没有起飞风险的情况下，验证
「电脑 → 数传 → 飞控」这条控制链路与 Offboard 模式切换逻辑是通的。

相比原始 test.py 的修正：

1. **模式解析修正**：PX4 的 custom_mode 是 (main_mode<<16)|(sub_mode<<24)
   的打包值，不是 0~13 的序号。原实现用 ArduPilot 式的 0~13 表，
   永远不会命中 OFFBOARD（真值是 0x60000=393216）。现改用 tools/px4_mode.py。
2. **连接可配置**：支持 ``--conn udpout:127.0.0.1:14555`` 等形式，
   因此可以配合 ``tools/sim_px4.py`` 在没有飞机时跑通整条逻辑。
3. **更可靠的读包**：一次循环内把缓冲区读空，而不是每轮只读一包，
   避免模式变化被延迟；并增加心跳发送（PX4 需要地面站心跳保持链路）。
4. **可自动化**：``--timeout`` / 退出码，便于 CI 或脚本判断成功与否。

用法::

    # 真机（USB 数传）
    python3 scripts/check_offboard.py --conn /dev/ttyUSB0 --baud 57600

    # 无硬件自测（另开一个终端跑 tools/sim_px4.py）
    python3 scripts/check_offboard.py --conn udpout:127.0.0.1:14555

退出码：0 = 已确认进入 OFFBOARD；1 = 超时/失败；2 = 依赖缺失。
"""

import argparse
import os
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:  # pragma: no cover
    sys.stderr.write("需要 pymavlink:  pip install pymavlink\n")
    sys.exit(2)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "tools"))
import px4_mode  # noqa: E402

# 只使能速度/位置，忽略加速度、力、偏航、偏航角速度（与 px4_control 节点一致）
TYPE_MASK_KEEPALIVE = 0b0000111000000111


def build_connection(conn, baud):
    if conn.startswith(("udp", "tcp", "serial")):
        return mavutil.mavlink_connection(conn, source_system=255, source_component=0)
    return mavutil.mavlink_connection(conn, baud=baud, source_system=255, source_component=0)


def send_setpoint(master):
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        TYPE_MASK_KEEPALIVE,
        0, 0, 0,        # 位置（掩码里已忽略）
        0, 0, 0,        # 速度：0 -> 原地悬停
        0, 0, 0,        # 加速度（忽略）
        0, 0,           # 偏航、偏航角速度（忽略）
    )


def main(argv=None):
    ap = argparse.ArgumentParser(description="PX4 Offboard 链路检查（无硬件可自测）")
    ap.add_argument("--conn", default="/dev/ttyUSB0",
                    help="连接串：串口设备或 udpin:/udpout:/tcp: 端点")
    ap.add_argument("--baud", type=int, default=57600, help="串口波特率，默认 57600")
    ap.add_argument("--timeout", type=float, default=60.0,
                    help="等待进入 OFFBOARD 的超时(秒)，0=一直等")
    ap.add_argument("--rate", type=float, default=10.0, help="setpoint 发送频率(Hz)")
    ap.add_argument("--no-heartbeat", action="store_true",
                    help="不发送地面站心跳（默认会发，PX4 需要它维持链路）")
    ap.add_argument("--stop-on-offboard", action="store_true", default=True,
                    help="进入 OFFBOARD 后退出（默认行为）")
    args = ap.parse_args(argv)

    print("连接 %s ..." % args.conn)
    master = build_connection(args.conn, args.baud)

    print("")
    print("开始以 %.0f Hz 发送 setpoint 并等待飞控心跳 ..." % args.rate)
    print("👉 真机上请把遥控器拨到 OFFBOARD；模拟器会满足条件后自动切换")
    print("")

    period = 1.0 / max(args.rate, 1e-6)
    t_begin = time.time()
    t_last_hb = 0.0
    current_mode = None
    offboard = False
    hb_count = 0
    hb_seen = False

    try:
        while True:
            now = time.time()
            if args.timeout and (now - t_begin) > args.timeout:
                if not hb_seen:
                    print("❌ 超时：没有收到飞控心跳，检查接线/波特率/端口")
                else:
                    print("⏱ 超时 %.0fs 未进入 OFFBOARD（当前模式 %s）"
                          % (args.timeout, current_mode or "未知"))
                return 1

            # 1) 持续发 setpoint：PX4 要求进入 OFFBOARD 前已有 setpoint 流
            send_setpoint(master)

            # 2) 定期发地面站心跳
            if not args.no_heartbeat and (now - t_last_hb) >= 1.0:
                t_last_hb = now
                master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)

            # 3) 把缓冲区读空，及时反映模式变化
            while True:
                msg = master.recv_match(blocking=False)
                if msg is None:
                    break
                if msg.get_type() != "HEARTBEAT":
                    continue
                hb_count += 1
                if not hb_seen:
                    hb_seen = True
                    print("✅ 心跳正常：sysid=%d compid=%d autopilot=%d 当前模式=%s"
                          % (msg.get_srcSystem(), msg.get_srcComponent(), msg.autopilot,
                             px4_mode.mode_name(msg.custom_mode)))
                name = px4_mode.mode_name(msg.custom_mode)
                if name != current_mode:
                    current_mode = name
                    print("🔥 飞控当前模式变为: 【%s】 (custom_mode=%d/0x%X, %s)"
                          % (name, msg.custom_mode, msg.custom_mode,
                             px4_mode.explain(msg.custom_mode)))
                if px4_mode.is_offboard(msg.custom_mode):
                    offboard = True
                    print("🎉 成功！电脑通过 %s 把飞控切进了 OFFBOARD" % args.conn)
                    print("   （真机上红灯常亮通常是没 GPS 的正常现象，与 OFFBOARD 无关）")
                    if args.stop_on_offboard:
                        return 0

            time.sleep(period)
    except KeyboardInterrupt:
        print("\n停止。")
        return 0 if offboard else 1


if __name__ == "__main__":
    sys.exit(main())
