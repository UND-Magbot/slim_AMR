"""곧게 들어온 뒤 반대로 도는 도착 회전 단축 (2026-11-20).

1↔2 147회: 진입 끝 -> 도착 완료 평균 10.5초 (고정 대기 1.2 + 0.45 rad/s 177도 + 고정 대기 1.2).
"""
import math
import types

from test_narrow_poi import ApiNode, make   # noqa: F401  (fixture 재사용)


def _odom(v=0.0, w=0.0):
    return types.SimpleNamespace(twist=types.SimpleNamespace(twist=types.SimpleNamespace(
        linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=w))))


def _turn_node(ApiNode, mode="open", lift="bottom"):
    poi = {"name": "1", "x": 2.0, "y": 0.0, "yaw": math.pi}
    n = make(ApiNode, (2.0, 0.0, 0.0), poi)
    n.nav_target = (2.0, 0.0, math.pi)
    n.lift = lift
    n._np_mode = mode
    n._np_turning = True
    n._turning = True
    n._turn_phase, n._turn_t, n._turn_pass = "settle", 0.0, 0
    n._pos_pass = n.POS_PASS_MAX
    n._face_yaw = None
    n._turn_seq = None
    n.pub_twist = n.pub_twist_free
    n.odom = _odom()
    return n


def test_open_poi_without_rack_turns_faster(ApiNode):
    assert _turn_node(ApiNode)._turn_wmax() == ApiNode.TURN_W_OPEN_NORACK
    # 2026-12-04 RACK_SAME_SPEED: 렉을 들어도(또는 모름) 열린 POI 에서는 같은 속도
    assert _turn_node(ApiNode, lift="top")._turn_wmax() == ApiNode.TURN_W_OPEN_NORACK   # 렉
    assert _turn_node(ApiNode, lift=None)._turn_wmax() == ApiNode.TURN_W_OPEN_NORACK    # 모름
    n0 = _turn_node(ApiNode, lift="top")
    n0.RACK_SAME_SPEED = False                                                      # 예전 동작
    assert n0._turn_wmax() == ApiNode.NP_TURN_W
    assert _turn_node(ApiNode, mode="narrow")._turn_wmax() == ApiNode.NP_TURN_W    # 좁은 곳
    n = _turn_node(ApiNode)
    n._np_turning = False
    assert n._turn_wmax() == ApiNode.TURN_W_MAX                                     # 일반 도착


def _ticks_until_spin(n, moving):
    dt = 1.0 / n.TURN_HZ
    k = 0
    while n._turn_phase == "settle" and k < 100:
        n.odom = _odom(w=0.05 if moving(k * dt) else 0.0)
        n._turn_tick()
        k += 1
    return k * dt


def test_settle_short_when_still(ApiNode):
    t = _ticks_until_spin(_turn_node(ApiNode), lambda t: False)
    assert t <= ApiNode.TURN_SETTLE_MIN_S + 0.11


def test_settle_waits_while_still_moving(ApiNode):
    t = _ticks_until_spin(_turn_node(ApiNode), lambda t: t < 0.7)
    assert 0.7 <= t <= 0.85
    t = _ticks_until_spin(_turn_node(ApiNode), lambda t: True)          # 안 멈추면 예전 한도
    assert abs(t - ApiNode.TURN_SETTLE_S) <= 0.11


def test_normal_arrival_keeps_full_settle(ApiNode):
    n = _turn_node(ApiNode)
    n._np_turning = False
    t = _ticks_until_spin(n, lambda t: False)
    assert t >= ApiNode.TURN_SETTLE_S - 0.01


def test_cancel_clears_np_turning(ApiNode):
    n = _turn_node(ApiNode)
    n._turn_timer = None
    n._turn_reset()
    assert n._np_turning is False


# ---- 2026-11-25 시험용 도착 반대 회전 방향 고정 (ARRIVE_TURN_FORCE) ----

def _spin_dirs(n, ticks=6):
    """settle 에서 spin 으로 넘어간 뒤 몇 번 더 불러 매번 나간 회전 부호를 모은다."""
    _ticks_until_spin(n, lambda t: False)
    out = []
    for _ in range(ticks):
        n._turn_tick()
        out.append(math.copysign(1.0, n._sim["w"]) if n._sim["w"] else 0.0)
    return n._turn_dir, out


def _near_reverse(ApiNode, err_deg, force=0, hint=0.0):
    n = _turn_node(ApiNode)
    # 목표 yaw 는 pi. 오차 err_deg 가 되게 로봇 방향을 둔다.
    n._sim["yaw"] = math.pi - math.radians(err_deg)
    n._turn_hint = hint
    n.ARRIVE_TURN_FORCE = force
    return n


def test_default_is_counterclockwise(ApiNode):
    # 2026-11-25 1↔2 A/B: 방향이 섞이면 POI 2 앞뒤 ±17mm, 한쪽 고정이면 ±7mm (ARRIVE_TURN_FORCE 주석)
    assert ApiNode.ARRIVE_TURN_FORCE == 1
    n = _turn_node(ApiNode)
    n._sim["yaw"] = math.pi + math.radians(178.0)               # 오차 -178도, 힌트도 시계
    n._turn_hint = -1.0
    d, ws = _spin_dirs(n)
    assert d == 1.0 and set(ws) == {1.0}


def test_force_zero_keeps_old_rule(ApiNode):
    d, ws = _spin_dirs(_near_reverse(ApiNode, -178.0, force=0))
    assert d == -1.0 and set(ws) == {-1.0}                     # 오차 쪽
    d, _ = _spin_dirs(_near_reverse(ApiNode, -178.0, force=0, hint=1.0))
    assert d == 1.0                                            # 힌트(돌던 방향)


def test_force_overrides_short_side_and_hint(ApiNode):
    d, ws = _spin_dirs(_near_reverse(ApiNode, -178.0, force=1, hint=-1.0))
    assert d == 1.0 and set(ws) == {1.0}                       # 먼 쪽(182도)으로 반시계, 매 주기 같은 방향
    d, ws = _spin_dirs(_near_reverse(ApiNode, 178.0, force=-1, hint=1.0))
    assert d == -1.0 and set(ws) == {-1.0}


def test_force_ignored_for_small_turns(ApiNode):
    d, _ = _spin_dirs(_near_reverse(ApiNode, 30.0, force=-1))
    assert d == 1.0                                            # 150도 아래는 평소처럼 가까운 쪽


def test_forced_long_way_finishes_at_target(ApiNode):
    n = _near_reverse(ApiNode, -178.0, force=1)
    _ticks_until_spin(n, lambda t: False)
    dt = 1.0 / n.TURN_HZ
    turned = 0.0
    for _ in range(int(20.0 / dt)):
        n._turn_tick()
        if n._turn_phase != "spin":
            break
        n._sim["yaw"] += n._sim["w"] * dt
        turned += n._sim["w"] * dt
    assert n._turn_phase == "settle"
    assert 175.0 < math.degrees(turned) < 185.0                # 한 바퀴 더 돌지 않는다
    assert abs(math.degrees(n._yaw_err())) < 3.0
