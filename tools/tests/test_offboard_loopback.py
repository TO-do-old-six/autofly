#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
无硬件 Offboard 回环测试
========================

真正把仓库里的两条链路跑起来（进程级、走真实 UDP MAVLink 编解码）：

    tools/sim_px4.py            ← 假飞控（PX4 行为）
    scripts/check_offboard.py   ← 仓库里的 Offboard 链路检查脚本

用例：
  1. 正向：模拟器条件满足后切 OFFBOARD  → 检查脚本必须退出码 0 且打印成功
  2. 反向：模拟器永不切 OFFBOARD        → 检查脚本必须失败(退出码 1)且不误报成功

需要 ``pymavlink``（纯 Python，pip 可装）::

    pip install pymavlink
    python3 -m unittest discover -s tools/tests -v
    # 或
    python3 tools/tests/test_offboard_loopback.py
"""

import os
import socket
import subprocess
import sys
import time
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(TESTS_DIR))
SIM = os.path.join(REPO, "tools", "sim_px4.py")
CHECK = os.path.join(REPO, "scripts", "check_offboard.py")

try:
    import pymavlink  # noqa: F401
    HAVE_PYMAVLINK = True
except ImportError:
    HAVE_PYMAVLINK = False


def free_udp_port():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]
    finally:
        sock.close()


def run_case(never_offboard, checker_timeout):
    """起一个模拟器 + 跑一次检查脚本，返回 (checker_stdout, checker_code, sim_stdout)。"""
    port = free_udp_port()
    endpoint = "udpin:127.0.0.1:%d" % port
    sim_cmd = [sys.executable, "-u", SIM, "--endpoint", endpoint,
               "--duration", str(checker_timeout + 8), "--quiet"]
    if never_offboard:
        sim_cmd.append("--never-offboard")
    sim = subprocess.Popen(sim_cmd, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True)
    time.sleep(1.2)   # 等模拟器绑定端口
    try:
        chk = subprocess.run(
            [sys.executable, "-u", CHECK, "--conn", "udpout:127.0.0.1:%d" % port,
             "--timeout", str(checker_timeout)],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            universal_newlines=True, timeout=checker_timeout + 20)
        code = chk.returncode
        out = chk.stdout
    finally:
        try:
            sim_out = sim.communicate(timeout=checker_timeout + 25)[0]
        except subprocess.TimeoutExpired:
            sim.kill()
            sim_out = sim.communicate()[0]
    return out, code, sim_out


@unittest.skipUnless(HAVE_PYMAVLINK, "需要 pymavlink: pip install pymavlink")
class TestOffboardLoopback(unittest.TestCase):

    def test_positive_reaches_offboard(self):
        out, code, sim_out = run_case(never_offboard=False, checker_timeout=8)
        self.assertEqual(code, 0, "应当成功进入 OFFBOARD\n--- checker ---\n%s\n--- sim ---\n%s"
                         % (out, sim_out))
        self.assertIn("OFFBOARD", out)
        self.assertIn("成功", out)
        self.assertIn("OFFBOARD", sim_out, "模拟器侧也应记录到 OFFBOARD 切换")

    def test_negative_never_reports_success(self):
        out, code, sim_out = run_case(never_offboard=True, checker_timeout=8)
        self.assertNotEqual(code, 0, "模拟器不切 OFFBOARD 时脚本不应返回成功\n%s" % out)
        self.assertNotIn("成功", out)
        # 提示文案里本来就有 OFFBOARD 字样，这里只断言「不曾真的切进 OFFBOARD」
        self.assertNotIn("【OFFBOARD】", out, "不应误报 OFFBOARD\n%s" % out)
        self.assertIn("【POSCTL】", out)


if __name__ == "__main__":
    unittest.main(verbosity=2)
