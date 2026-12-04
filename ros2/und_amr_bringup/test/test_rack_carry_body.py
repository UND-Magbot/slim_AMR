"""렉을 든 동안 차체 (2026-12-04, rack_carry.py RackCarryBodyMixin · scan_merger.drop_legs).

16:21 2차 시나리오: 렉을 들고 3 에서 떠날 때 다리가 라이다에 보여 '회전할 공간 없음' 3번 -> 실패.
"""
import json
import math
import types

import numpy as np
import pytest

from und_amr_bringup.rack_carry import RackCarryBodyMixin, carry_geometry, footprint_str

W_LS, D_LS = 0.423, 0.566            # ls_origin (carts.yaml)


def test_geometry_ls_origin_rack_center_71mm_ahead():
    """2차 시나리오 진입 끝: 렉 중심 71mm 앞, 축 방향 그대로."""
    legs, L, W = carry_geometry((0.0, 0.0, 0.0), (0.071, 0.0, 0.0), W_LS, D_LS, 0.07, 0.42, 0.153)
    xs = sorted({p[0] for p in legs})
    ys = sorted({p[1] for p in legs})
    assert xs == pytest.approx([0.071 - 0.283, 0.071 + 0.283])
    assert ys == pytest.approx([-0.2115, 0.2115])
    assert W == pytest.approx(0.2815) and L == pytest.approx(0.424)


def test_geometry_in_any_frame_and_rack_yaw_folded():
    """로봇 · 렉이 지도 어디에 있든 로봇 기준 값은 같다. 렉 yaw 가 180도 달라도 같은 네 점."""
    a = 0.9
    rob = (3.0, -2.0, a)
    c = (3.0 + 0.071 * math.cos(a), -2.0 + 0.071 * math.sin(a), a + math.pi)
    legs, L, W = carry_geometry(rob, c, W_LS, D_LS, 0.07, 0.42, 0.153)
    ref, _, _ = carry_geometry((0, 0, 0), (0.071, 0, 0), W_LS, D_LS, 0.07, 0.42, 0.153)
    assert sorted(legs) == pytest.approx(sorted(ref), abs=1e-3)
    assert W == pytest.approx(0.2815, abs=1e-3)


def test_footprint_str():
    assert footprint_str(0.424, 0.2815) == \
        "[[0.424, 0.281], [0.424, -0.281], [-0.424, -0.281], [-0.424, 0.281]]" or \
        footprint_str(0.424, 0.2815).startswith("[[0.424, 0.28")


class Bot(RackCarryBodyMixin):
    JOB_HALF_L, JOB_HALF_W = 0.420, 0.153

    def __init__(self, tmp_path, robot=(1.0, 2.0, 0.5), docked_at=0.071):
        self.CARRY_FILE = str(tmp_path / "carry.json")
        self.r = robot
        ca, sa = math.cos(robot[2]), math.sin(robot[2])
        self._docked = {"poi": "대차1", "cart": "ls_origin",
                        "c": (robot[0] + docked_at * ca, robot[1] + docked_at * sa, robot[2])}
        self.pubbed = []
        self.logs = []
        self.nav_cli = types.SimpleNamespace(server_is_ready=lambda: False)
        self._carry_init()

    def create_publisher(self, *a):
        return types.SimpleNamespace(publish=lambda m: self.pubbed.append(json.loads(m.data)))

    def tf_pose(self, target="map"):
        return {"x": self.r[0], "y": self.r[1], "yaw": self.r[2]}

    def _cart_spec(self, cart):
        return {"width": W_LS, "depth": D_LS}

    def get_logger(self):
        return types.SimpleNamespace(info=self.logs.append, warn=self.logs.append)


def test_lift_top_sets_carry_and_bottom_clears(tmp_path):
    b = Bot(tmp_path)
    assert b.pubbed[-1]["legs"] == [] and b._body_LW() == (0.42, 0.153)
    for _ in range(3):                               # 1초마다 같은 top 이 와도 한 번만
        b._carry_on_lift("top")
    assert len(b.pubbed) == 2 and len(b.pubbed[-1]["legs"]) == 4
    L, W = b._body_LW()
    assert W == pytest.approx(0.2115 + 0.0425, abs=1e-3) and L == pytest.approx(0.42, abs=1e-3)
    assert b._carry["box"] == pytest.approx([0.071 - 0.283 - 0.0425, 0.071 + 0.283 + 0.0425, -0.254, 0.254], abs=1e-3)
    assert b.pubbed[-1]["box"] == pytest.approx([-L, L, -W, W])          # 빼는 상자 = footprint
    assert (tmp_path / "carry.json").exists()
    b._carry_on_lift("down")                         # 내리는 중에는 그대로
    assert b._body_LW()[1] > 0.2
    b._carry_on_lift("bottom")
    assert b.pubbed[-1]["legs"] == [] and b._body_LW() == (0.42, 0.153)
    assert not (tmp_path / "carry.json").exists()
    b._carry_on_lift("bottom")
    assert len(b.pubbed) == 3                        # 또 내지 않는다


def test_lift_top_away_from_rack_does_not_guess(tmp_path):
    b = Bot(tmp_path, docked_at=0.6)                 # 마지막 진입 자리에서 멀다
    b._carry_on_lift("top")
    b._carry_on_lift("top")
    assert b._carry is None and b._body_LW() == (0.42, 0.153)
    assert sum("렉 다리를 모름" in x for x in b.logs) == 1


def test_restart_with_lift_up_restores_saved(tmp_path):
    b = Bot(tmp_path)
    b._carry_on_lift("top")
    saved = b._carry
    b2 = Bot(tmp_path)                               # api_node 다시 띄움
    b2._docked = None                                # 진입 기준은 메모리라 사라짐
    b2._carry_on_lift("top")
    assert [list(p) for p in b2._carry["legs"]] == [list(p) for p in saved["legs"]] and b2.pubbed[-1]["legs"]


def test_sweep_uses_carried_body(ApiNode, tmp_path):
    """렉 다리 점은 차체 안(자기 몸) — 회전을 막지 않는다. 렉까지 넓힌 몸이 쓸고 가는 벽은 막는다."""
    n = ApiNode.__new__(ApiNode)
    legs, L, W = carry_geometry((0, 0, 0), (0.071, 0, 0), W_LS, D_LS, 0.07, 0.42, 0.153)
    leg_pts = np.array(legs)
    assert n._sweep_hits(np.repeat(leg_pts, 3, 0), math.radians(90)) >= n.SPIN_PTS   # 예전: 다리에 막힘
    n._carry = {"L": L, "W": W, "legs": legs}
    assert n._sweep_hits(np.repeat(leg_pts, 3, 0), math.radians(90)) == 0
    wall = np.array([[0.0, 0.47 + 0.01 * k] for k in range(5)])                     # 옆 0.47m 벽
    n._carry = None
    assert n._sweep_hits(wall, math.radians(90)) < n.SPIN_PTS                         # 렉 없으면 돈다
    n._carry = {"L": L, "W": W, "legs": legs}
    assert n._sweep_hits(wall, math.radians(90)) >= n.SPIN_PTS                        # 렉 들면 닿는다


def test_scan_merger_drops_only_leg_points():
    from und_amr_bringup.scan_merger import ScanMerger
    s = ScanMerger.__new__(ScanMerger)
    s.legs, s.leg_r = np.zeros((0, 2)), 0.10
    P = np.array([[0.354, 0.2115], [0.36, 0.25], [-0.212, -0.2115], [1.5, 0.0], [0.354, 0.40]])
    assert len(s.drop_legs(P)) == 5
    legs, _, _ = carry_geometry((0, 0, 0), (0.071, 0, 0), W_LS, D_LS, 0.07, 0.42, 0.153)
    s.legs = np.array(legs)
    out = s.drop_legs(P)
    assert out.tolist() == [[1.5, 0.0], [0.354, 0.40]]


def test_no_docked_uses_rack_seen_under_robot(tmp_path):
    """api_node 를 다시 띄워 진입 기준 · 저장 파일이 없으면 라이다로 로봇 밑 렉을 쓴다."""
    b = Bot(tmp_path)
    b._docked = None
    b._job_pick_near = lambda xy, r: {"x": b.r[0] + 0.071 * math.cos(b.r[2]),
                                      "y": b.r[1] + 0.071 * math.sin(b.r[2]),
                                      "yaw": b.r[2], "cart": "ls_origin"}
    b._carry_on_lift("top")
    assert b._carry is not None and b._body_LW()[1] == pytest.approx(0.254, abs=1e-3)


def test_saved_beats_lidar_guess(tmp_path):
    b = Bot(tmp_path)
    b._carry_on_lift("top")
    b2 = Bot(tmp_path)
    b2._docked = None
    b2._job_pick_near = lambda xy, r: (_ for _ in ()).throw(AssertionError("저장 값이 먼저"))
    b2._carry_on_lift("top")
    assert b2._carry is not None


def test_scan_merger_drops_everything_inside_carried_box():
    from und_amr_bringup.scan_merger import ScanMerger
    s = ScanMerger.__new__(ScanMerger)
    s.legs, s.leg_r = np.array([[0.2, 0.2]]), 0.10
    s.carry_box = [-0.39, 0.30, -0.30, 0.30]
    P = np.array([[-0.13, 0.28], [0.0, 0.0], [-0.33, -0.44], [1.0, 0.0], [0.31, 0.0]])
    assert s.drop_legs(P).tolist() == [[-0.33, -0.44], [1.0, 0.0], [0.31, 0.0]]


class LearnBot(Bot):
    """곧게 나오는 동안 /scan 을 흉내: 렉과 함께 움직이는 점(로봇 기준 고정) + 지도에 고정된 점."""
    def __init__(self, tmp_path, carried=(), world=()):
        super().__init__(tmp_path, robot=(0.0, 0.0, 0.0))
        import threading
        self.lock = threading.Lock()
        self.carried, self.world = list(carried), list(world)
        self.k = 0
        self._carry_on_lift("top")

    def step_scan(self, x):
        from builtin_interfaces.msg import Time
        pts = list(self.carried) + [(wx - x, wy) for wx, wy in self.world]
        n = 720
        r = np.full(n, np.inf)
        inc = 2 * math.pi / n
        for px, py in pts:
            i = int((math.atan2(py, px) + math.pi) / inc) % n
            r[i] = min(r[i], math.hypot(px, py))
        self.k += 1
        self.scan = types.SimpleNamespace(ranges=r.tolist(), angle_min=-math.pi, angle_increment=inc,
                                          range_min=0.05, header=types.SimpleNamespace(stamp=Time(sec=self.k)))
        self._carry_learn_add({"x": x, "y": 0.0})


def run_learn(b, dist=1.0):
    b._carry_learn_reset()
    for i in range(41):
        b.step_scan(dist * i / 40)
    b._carry_learn_finish()


def test_learn_extends_box_to_parts_moving_with_rack(tmp_path):
    """3차 시나리오에서 다리 밖에 늘 보이던 점 (-0.33,-0.44) (-0.13,+0.33) 이 렉이면 상자를 거기 + 1cm 까지."""
    b = LearnBot(tmp_path, carried=[(-0.33, -0.44), (-0.13, 0.33)], world=[(2.0, 0.0), (1.5, 0.6)])
    run_learn(b)
    bx = b._carry["box"]
    assert b._carry["learned"]
    assert bx[2] == pytest.approx(-0.44 - 0.01, abs=0.03) and bx[3] == pytest.approx(0.33 + 0.01, abs=0.03)
    assert bx[1] == pytest.approx(0.071 + 0.283 + 0.0425, abs=1e-3)          # 앞은 실측 그대로
    assert b._body_LW()[1] == pytest.approx(abs(bx[2]), abs=1e-3)
    L, W = b._body_LW()
    assert b.pubbed[-1]["box"] == pytest.approx([-L, L, -W, W])


def test_learn_ignores_parallel_wall(tmp_path):
    """렉 옆 15cm 에 나란한 벽 = 로봇 기준으로는 늘 같은 자리 -> 렉보다 길게 이어지면 벽."""
    wall = [(x / 50.0, -0.40) for x in range(-40, 150)]
    b = LearnBot(tmp_path, world=wall)
    spec = list(b._carry["box"])
    run_learn(b)
    assert b._carry["box"] == spec and not b._carry["learned"]


def test_learn_needs_motion(tmp_path):
    b = LearnBot(tmp_path, carried=[(-0.13, 0.33)])
    b._carry_learn_reset()
    for _ in range(40):
        b.step_scan(0.0)                              # 서 있음
    b._carry_learn_finish()
    assert not b._carry["learned"]


def test_point_inside_footprint_is_always_dropped(tmp_path):
    """6차: 캐스터판 끝 (+0.27, +0.24) 가 footprint 안인데 남아 nav2 가 계속 못 갔다."""
    from und_amr_bringup.scan_merger import ScanMerger
    b = Bot(tmp_path)
    b._carry_on_lift("top")
    s = ScanMerger.__new__(ScanMerger)
    d = b.pubbed[-1]
    s.legs, s.leg_r, s.carry_box = np.array(d["legs"]), d["r"], d["box"]
    L, W = b._body_LW()
    P = np.array([[0.27, 0.24], [L - 0.005, W - 0.005], [-L + 0.005, -W + 0.005], [L + 0.02, 0.0], [0.0, W + 0.02]])
    assert np.allclose(s.drop_legs(P), [[L + 0.02, 0.0], [0.0, W + 0.02]])


LEGS7 = np.array([[0.22, 0.21], [0.21, -0.22], [-0.35, 0.21], [-0.35, -0.22]])   # 7차 실측
FRONT, REAR = (0.354, 0.115), (-0.353, -0.119)


def _sm(legs=LEGS7):
    from und_amr_bringup.scan_merger import ScanMerger
    s = ScanMerger.__new__(ScanMerger)
    s.legs = np.asarray(legs, float).reshape(-1, 2)
    s.leg_shadow_w, s.leg_shadow_len = 0.06, 0.8
    return s


def _shadow(s, lidar, pts):
    P = np.asarray(pts, float)
    r = np.hypot(P[:, 0] - lidar[0], P[:, 1] - lidar[1])
    return s.leg_shadow(lidar[0], lidar[1], P[:, 0], P[:, 1], r).tolist()


def test_leg_shadow_drops_points_right_behind_a_leg():
    """3차 뒤 라이다 (-0.33,-0.44): 뒤 오른쪽 다리 중심에서 빔까지 1.3cm -> 그림자.
    앞 라이다 쪽 가짜 (0.06,+0.43) (-0.13,+0.33) 은 8.7~10.5cm 라 그림자가 아니다(아래 ghost 가 맡는다)."""
    s = _sm()
    assert _shadow(s, REAR, [(-0.33, -0.44)]) == [True]
    assert _shadow(s, FRONT, [(0.06, 0.43), (-0.13, 0.33)]) == [False, False]


def _gm():
    import types
    from und_amr_bringup.scan_merger import ScanMerger
    s = ScanMerger.__new__(ScanMerger)
    s.carry_box = [-0.49, 0.49, -0.26, 0.26]
    s.legs = LEGS7
    s.logs = []
    s.get_logger = lambda: types.SimpleNamespace(info=s.logs.append, warn=s.logs.append)
    s.ghost_reset(clear_mask=True)
    return s


def _drive(s, ghost=(), world=(), dist=1.2, steps=60, yaw=0.0, jitter=0.02):
    rng = np.random.default_rng(1)
    for i in range(steps + 1):
        x = dist * i / steps
        # 가짜 점은 실측처럼 ±2cm 흔들린다 (4cm 칸 경계를 오감)
        g = [(gx + rng.uniform(-jitter, jitter), gy + rng.uniform(-jitter, jitter)) for gx, gy in ghost]
        pts = g + [(wx - x, wy) for wx, wy in world]
        P = np.asarray(pts, float).reshape(-1, 2)
        s.ghost_learn(P, None, pose=(x, 0.0, yaw))


def test_ghost_attached_to_robot_is_learned_and_dropped():
    """7차: 렉을 들면 로봇 왼쪽 (+0.08,+0.43) 에 늘 생기는 점. 지나가는 실제 물체는 남는다."""
    s = _gm()
    _drive(s, ghost=[(0.08, 0.43), (0.06, 0.45)], world=[(1.0, 0.5), (1.5, -0.6)])
    assert s.g_mask
    out = s.ghost_drop(np.array([[0.08, 0.43], [0.07, 0.44], [0.0, 0.0 + 0.6], [0.6, -0.5]]))
    assert out.tolist() == [[0.0, 0.6], [0.6, -0.5]]
    assert any("가짜 점" in x for x in s.logs)


def test_ghost_ignores_parallel_wall_and_needs_motion():
    s = _gm()
    wall = [(x / 25.0, 0.45) for x in range(-40, 80)]          # 왼쪽 0.45m 나란한 벽 (지도에 고정)
    _drive(s, world=wall)
    assert not s.g_mask                                         # 벽은 가짜로 안 봄
    s2 = _gm()
    _drive(s2, ghost=[(0.08, 0.43)], dist=0.0)                  # 서 있음
    assert not s2.g_mask


def test_ghost_mask_cleared_when_rack_lowered():
    s = _gm()
    _drive(s, ghost=[(0.08, 0.43)])
    assert s.g_mask
    s.ghost_reset(clear_mask=True)
    assert not s.g_mask


def test_leg_shadow_keeps_real_things():
    s = _sm()
    # 다리와 33도 비껴 있는 1m 앞 물체, 다리 방향이지만 2m 뒤 벽, 라이다와 다리 사이(다리 앞) 점
    assert _shadow(s, FRONT, [(0.0, 1.0), (0.354 - 1.6, 0.115 + 1.15), (0.30, 0.15)]) == [False, False, False]
    assert _shadow(_sm(legs=[]), FRONT, [(0.06, 0.43)]) == [False]          # 렉 없으면 아무것도 안 뺌


def test_ghost_mask_saved_per_cart_and_loaded_on_next_lift(tmp_path):
    """다음에 같은 렉을 들면 움직이기 전부터 뺀다 (사용자: '렉들고있는데 그래도 계속 점들이 보이는데?')."""
    import json as _j
    s = _gm()
    s.GHOST_FILE = str(tmp_path / "ghost.json")
    s.g_cart = "ls_origin"
    _drive(s, ghost=[(0.08, 0.43)])
    assert s.g_mask and _j.load(open(s.GHOST_FILE))["ls_origin"]
    s2 = _gm()
    s2.GHOST_FILE = s.GHOST_FILE
    s2.legs = np.zeros((0, 2))
    msg = types.SimpleNamespace(data=_j.dumps({"legs": [[0.2, 0.2]], "r": 0.1, "box": [-0.49, 0.49, -0.26, 0.26],
                                               "cart": "ls_origin"}))
    s2.on_legs(msg)
    assert s2.g_mask == s.g_mask
    assert len(s2.ghost_drop(np.array([[0.08, 0.43]]))) == 0         # 서 있어도 바로 빠짐
    s2.on_legs(types.SimpleNamespace(data=_j.dumps({"legs": [], "r": 0.1, "box": None, "cart": None})))
    assert not s2.g_mask


def test_ghost_far_from_legs_is_not_learned():
    """8차: 다리에서 먼 (+0.62,+0.58) 같은 칸은 함께 움직여 보여도 배우지 않는다 (진짜 장애물을 놓치지 않게)."""
    s = _gm()
    _drive(s, ghost=[(0.62, 0.58), (0.70, -0.50), (0.08, 0.43)])
    cs = [((x + 0.5) * 0.04, (y + 0.5) * 0.04) for x, y in s.g_mask]
    assert cs and all(min(math.hypot(px - lx, py - ly) for lx, ly in LEGS7) <= 0.30 for px, py in cs)
