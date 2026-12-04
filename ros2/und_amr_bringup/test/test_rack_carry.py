"""렉을 든 채 출발 — 먼저 렉 축을 따라 곧게 빠져나온다 (2026-12-04, rack_carry.py).

가상 로봇: pub_twist_free 지령을 그대로 적분한다(오돔 = 지도).
"""
import math
import types

import pytest

from und_amr_bringup.rack_carry import RackCarryOutMixin


class Pub:
    def __init__(self):
        self.tw = (0.0, 0.0)
        self.n = 0

    def publish(self, t):
        self.tw = (t.linear.x, t.angular.z)
        self.n += 1


class Bot(RackCarryOutMixin):
    LIFT_LOADED = ("top", "stopped")
    JOB_EXIT_NEAR = 0.35
    JOB_EXIT_YAW = 0.52
    JOB_HALF_L = 0.420
    JOB_EXIT_CLEAR = 0.30
    JOB_EXIT_V_MAX = 0.12

    def __init__(self, cart_yaw=0.7, robot=None, lift="top"):
        self.r = list(robot or (1.0, 2.0, cart_yaw))
        self.lift = lift
        self._docked = {"poi": "대차1", "cart": "ls_origin", "c": (1.0, 2.0, cart_yaw)}
        self.estop, self.control_mode = False, "auto"
        self.nav_seq, self.nav_state, self.nav_msg = 1, "sending", ""
        self.pub_twist_free = Pub()
        self.sent = []
        self.blocked = False
        self.timers = []
        self.logs = []
        self.rco = {"state": "idle"}

    # --- api_node 에서 오는 것들
    def tf_pose(self, target="map"):
        return {"x": self.r[0], "y": self.r[1], "yaw": self.r[2]}

    def _cart_spec(self, cart):
        return {"depth": 0.685}

    def _exit_front_blocked(self):
        return self.blocked

    def _pub_zero(self):
        self.pub_twist_free.tw = (0.0, 0.0)

    def _dispatch_after_out(self, *a):
        self.sent.append(a)

    def create_timer(self, dt, cb):
        self.timers.append(cb)
        return cb

    def destroy_timer(self, t):
        self.timers.remove(t)

    def get_logger(self):
        lg = self.logs
        return types.SimpleNamespace(info=lg.append, warn=lg.append)

    def step(self, dt):
        v, w = self.pub_twist_free.tw
        self.r[2] += w * dt
        self.r[0] += v * math.cos(self.r[2]) * dt
        self.r[1] += v * math.sin(self.r[2]) * dt

    def run(self, max_s=60.0):
        dt = 1.0 / self.RCO_HZ
        for _ in range(int(max_s / dt)):
            if not self.timers:
                return
            self.timers[0]()
            self.step(dt)


def start(b):
    info = b._rco_needed()
    assert info is not None
    b._rco_start(info, "G", b.nav_seq, 5.0, 5.0, 0.0, True)
    return info


@pytest.mark.parametrize("lat,deg", [(0.0, 0.0), (0.02, 1.5), (-0.03, -2.0)])
def test_carry_out_goes_straight_along_axis_then_dispatches(lat, deg):
    a = 0.7
    ux, uy = math.cos(a), math.sin(a)
    b = Bot(a, robot=(1.0 - lat * uy, 2.0 + lat * ux, a + math.radians(deg)))
    info = start(b)
    want = 0.685 / 2 + 0.420 + 0.30
    assert abs(info["target"] - want) < 1e-9
    peak = 0.0
    for _ in range(int(60 * b.RCO_HZ)):
        if not b.timers:
            break
        b.timers[0]()
        peak = max(peak, b.pub_twist_free.tw[0])
        assert abs(b.pub_twist_free.tw[1]) <= b.RCO_W_MAX + 1e-9      # 부드럽게
        b.step(1 / b.RCO_HZ)
    assert b.rco["state"] == "done" and len(b.sent) == 1 and b.sent[0][0] == "G"
    s, e, th = b._rco_axis(b.r, (1.0, 2.0, a))
    assert want - 0.01 < s < want + 0.03
    assert abs(e) < abs(lat) + 0.005                                  # 축에서 더 벌어지지 않음
    assert abs(math.degrees(th)) < 1.0
    assert peak <= b.JOB_EXIT_V_MAX + 1e-9                            # 렉 나오기 속도 상한


def test_backwards_heading_uses_folded_axis():
    """렉 축은 90도 주기 — 도킹 기준 yaw 가 로봇과 180도 달라도 로봇 머리 쪽으로 나간다."""
    b = Bot(0.7, robot=(1.0, 2.0, 0.7))
    b._docked["c"] = (1.0, 2.0, 0.7 + math.pi)
    start(b)
    b.run()
    assert b.rco["state"] == "done"
    assert math.cos(0.7) * (b.r[0] - 1.0) + math.sin(0.7) * (b.r[1] - 2.0) > 0.9


@pytest.mark.parametrize("lift", ["bottom", "down", None])
def test_not_needed_without_rack(lift):
    assert Bot(lift=lift)._rco_needed() is None


def test_not_needed_far_from_rack_spot():
    b = Bot(0.7)
    b.r = [1.0 + 0.5 * math.cos(0.7), 2.0 + 0.5 * math.sin(0.7), 0.7]
    assert b._rco_needed() is None                                    # 이미 나와 있음
    b._docked = None
    assert b._rco_needed() is None


def test_not_needed_when_facing_sideways():
    b = Bot(0.7)
    b.r[2] = 0.7 + math.radians(45)
    assert b._rco_needed() is None


def test_stop_or_new_goal_cancels():
    b = Bot()
    start(b)
    for _ in range(10):
        b.timers[0](); b.step(1 / b.RCO_HZ)
    assert b.pub_twist_free.tw[0] > 0
    b.nav_seq += 1                                                    # 정지 · 새 목표
    b.timers[0]()
    assert b.rco["state"] == "canceled" and b.pub_twist_free.tw == (0.0, 0.0)
    assert not b.timers and not b.sent


def test_rco_cancel_called_twice_is_harmless():
    b = Bot()
    start(b)
    assert b.rco_cancel() and not b.rco_cancel()
    assert not b.timers


def test_blocked_front_waits_then_continues():
    b = Bot()
    start(b)
    b.blocked = True
    for _ in range(int(60 * b.RCO_HZ)):                               # 한도(40초)보다 오래 막혀도
        b.timers[0](); b.step(1 / b.RCO_HZ)
        assert b.pub_twist_free.tw == (0.0, 0.0)
    assert b.rco["state"] == "leaving" and "장애물" in b.nav_msg
    b.blocked = False
    b.run()
    assert b.rco["state"] == "done" and len(b.sent) == 1


def test_new_goal_while_leaving_replaces_pending():
    b = Bot()
    start(b)
    b.timers[0]()
    b.nav_seq += 1
    info = b._rco_needed()
    b._rco_start(info, "G2", b.nav_seq, 7.0, 7.0, 0.0, True)
    assert len(b.timers) == 1                                         # 타이머 하나 그대로
    b.run()
    assert b.sent and b.sent[0][0] == "G2"
