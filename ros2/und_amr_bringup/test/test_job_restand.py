"""렉 축에서 조금 벗어나도 그 자리에서 진입 (2026-12-04).

사용자: "살짝벗어나도 거기서 진행하면되지않아?". 30mm 넘으면 옆으로 짧게 다시 섰는데 그 이동이
45~116mm 어긋나 한계를 넘겨 실패했다(16:31 · 16:43). 한계(JOB_LAT_MAX 0.15) 안이면 바로 돌아서 진입.
"""
import math
import types

import pytest


def make(ApiNode, lat):
    n = ApiNode.__new__(ApiNode)
    n.get_logger = lambda: types.SimpleNamespace(info=lambda *a: None, warn=lambda *a: None)
    n._job_base_limits = lambda: {"max_linear_mps": 0.6, "max_angular_rps": 1.5, "min_turn_radius_m": 0.5}
    n._job_look_tick = lambda: True
    n._job_last = {"cart": "ls_origin", "x": 0.0, "y": 0.0, "yaw": 0.0, "score": 0.9}
    n._job_clearance_error = lambda c: None
    n._job_pose = lambda *a: (1.8, 0.0, math.pi)
    n._job_faced = True
    n._job_poi = {"standoff": 1.8}
    n._job_axis_off = lambda rp, c: (0.0, lat, 0.0, None)
    n._job_lat_max = lambda c, distance=None: min(n.JOB_LAT_MAX, 0.258)
    n._job_restand = 0
    n.spins, n.gotos, n.fails = [], [], []
    n._job_spin_start = lambda *a, **k: n.spins.append(a)
    n._job_stand_point = lambda rp, c: (1.8, 0.0, math.pi)
    n._job_stand_ok = lambda sp: True
    n.nav_goto = lambda *a, **k: n.gotos.append(a) or (True, "")
    n._job_fail = lambda m: n.fails.append(m)
    n.job = {"state": "looking", "cart": "ls_origin"}
    return n


@pytest.mark.parametrize("lat", [0.02, 0.051, -0.086, 0.14])
def test_inside_limit_enters_from_there(ApiNode, lat):
    n = make(ApiNode, lat)
    n._job_looking()
    assert n.gotos == [] and n.fails == [] and len(n.spins) == 1      # 다시 서지 않고 돌아선다


def test_beyond_limit_restands_then_fails(ApiNode):
    n = make(ApiNode, 0.17)
    n._job_looking()
    assert len(n.gotos) == 1 and n.spins == []
    n._job_restand = n.JOB_RESTAND_MAX
    n._job_looking()
    assert n.fails and "벗어나" in n.fails[-1]


def test_limit_value_within_steering_capacity(ApiNode):
    assert ApiNode.JOB_LAT_MAX == 0.15 and ApiNode.JOB_RESTAND_LAT >= ApiNode.JOB_LAT_MAX
