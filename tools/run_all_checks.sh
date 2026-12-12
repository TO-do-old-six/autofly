#!/usr/bin/env bash
# 一键跑完所有离线验证（不需要 ROS / 不需要飞机）
#
#   1. 静态逻辑校验 (tools/verify_logic.py)
#   2. 单元测试     (tools/tests/*)
#   3. Offboard 回环测试（需要 pymavlink；缺失时会尝试在 .venv-verify 里自动装）
#
# 用法:  bash tools/run_all_checks.sh
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PYTHON:-python3}"
fail=0

echo "=============================================================="
echo " 1/3 静态逻辑校验（源码 / launch / 话题链路）"
echo "=============================================================="
"$PY" "$ROOT/tools/verify_logic.py" || fail=1

echo
echo "=============================================================="
echo " 2/3 准备测试环境（pymavlink）"
echo "=============================================================="
TEST_PY="$PY"
if "$PY" -c "import pymavlink" >/dev/null 2>&1; then
  echo "已安装 pymavlink，直接用当前解释器: $PY"
else
  VENV="$ROOT/.venv-verify"
  echo "当前解释器没有 pymavlink，尝试使用 $VENV ..."
  if [[ ! -x "$VENV/bin/python" ]]; then
    "$PY" -m venv "$VENV" >/dev/null 2>&1 || true
  fi
  if [[ -x "$VENV/bin/python" ]]; then
    "$VENV/bin/python" -m pip install -q --disable-pip-version-check pymavlink >/dev/null 2>&1 || true
  fi
  if [[ -x "$VENV/bin/python" ]] && "$VENV/bin/python" -c "import pymavlink" >/dev/null 2>&1; then
    TEST_PY="$VENV/bin/python"
    echo "已在 $VENV 中准备好 pymavlink"
  else
    echo "⚠ 没有 pymavlink，回环测试将被跳过（pip install pymavlink 后可完整运行）"
  fi
fi

echo
echo "=============================================================="
echo " 3/3 单元测试 + Offboard 回环"
echo "=============================================================="
"$TEST_PY" -m unittest discover -s "$ROOT/tools/tests" -v || fail=1

echo
if [[ "$fail" == "0" ]]; then
  echo "✅ 全部检查通过"
else
  echo "❌ 有检查未通过，请查看上面的输出"
fi
exit "$fail"
