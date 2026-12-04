"""외부 입력(근접센서 · ESTOP · 버튼) 핀 레벨 전달 (2026-12-04, 1단계: 읽어서 알리기만).

펌웨어 io_in.c 줄:  [IO] PC0=1 PE1=1 PB7=1 PB4=1 PB3=1 PD3=1 PA15=1 ch=PB3
"""
import json
import types

from test_yaw_hold import BaseNode, _node   # noqa: F401  (fixture 재사용)

LINE = "[IO] PC0=1 PE1=1 PB7=1 PB4=1 PB3=%d PD3=1 PA15=1 ch=%s"


def _io_node(BaseNode):
    n = _node(BaseNode, 0.0)
    n.io = {}
    n.out, n.logs = [], []
    n.pub_io = types.SimpleNamespace(publish=lambda m: n.out.append(json.loads(m.data)))
    n.get_logger = lambda: types.SimpleNamespace(info=lambda s: n.logs.append(s),
                                                 warn=lambda *a: None, error=lambda *a: None)
    return n


def test_io_line_publishes_levels_and_logs_change(BaseNode):
    n = _io_node(BaseNode)
    n._on_io_line(LINE % (1, "-"))                 # 주기 줄: 로그 없음
    assert n.logs == [] and n.out[-1]["changed"] is None
    pins = {q["pin"]: q for q in n.out[-1]["pins"]}
    assert list(pins) == ["PC0", "PE1", "PB7", "PB4", "PB3", "PD3", "PA15"]
    assert pins["PB3"]["name"] == "ESTOP" and pins["PB3"]["level"] == 1
    n._on_io_line(LINE % (0, "PB3"))               # ESTOP 핀이 바뀜
    assert n.out[-1]["changed"] == "PB3"
    assert {q["pin"]: q["level"] for q in n.out[-1]["pins"]}["PB3"] == 0
    assert len(n.logs) == 1 and "ESTOP" in n.logs[0] and "1 -> 0" in n.logs[0]


def test_io_garbage_line_ignored(BaseNode):
    n = _io_node(BaseNode)
    n._on_io_line("[IO] usage")                    # 진단 줄은 로그에만 남기고 발행 안 함
    assert n.out == [] and len(n.logs) == 1
