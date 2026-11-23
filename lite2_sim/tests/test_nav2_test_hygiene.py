"""Ratchet：nav2 测试只能通过公开 API/时钟驱动，禁止伪造被测机制观测的状态。

约定来源（2026-11-22 交叉审查）：
* 允许：`_last_connect_attempt = 0.0` 这类**时间加速器**（不改变因果关系）。
* 禁止：写 `_last_rx_monotonic` / `_received_monotonic` / `_watchdog_armed`
  等"机制本应自己观测到的状态"——它会让断言只能证明"若状态成立则动作成立"，
  掩盖生产死分支。
"""
from pathlib import Path

FORBIDDEN_WRITES = ("_last_rx_monotonic =", "_received_monotonic =",
                    "_watchdog_armed =")

#: 只减不增：当前基线为 0。任何新增违规或放宽此常量都必须经过一次显式评审。
MAX_OFFENDERS = 0


def test_nav2_tests_do_not_fake_internal_mechanism_state():
    root = Path(__file__).parent
    offenders = []
    for path in sorted(root.glob("test_nav2_*.py")):
        if path.name == Path(__file__).name:
            continue
        text = path.read_text(encoding="utf-8")
        for token in FORBIDDEN_WRITES:
            if token in text:
                offenders.append("%s: %s" % (path.name, token.strip()))
    assert len(offenders) <= MAX_OFFENDERS, offenders