"""렉을 든 채 출발할 때 먼저 렉 축을 따라 곧게 빠져나온다 (2026-12-04) — api_node 믹스인.

사용자: "렉을 들고 나갈때는 렉나오기 처럼 일정부분 나오고 나서 출발해야해".
같은 날 대차1 에 진입해 리프트를 올린 뒤 바로 3 으로 보냈더니, 렉 자리 안에서 nav2 가
23도 경로를 따라 꺾다가 RPP 'detected collision ahead' 를 0.5초마다 내고 20초 만에 이동 실패.

- 조건: 리프트가 렉을 들 수 있는 상태(LIFT_LOADED)이고, 로봇이 마지막으로 진입을 마친 렉 기준
  (_docked["c"], 오돔) 의 중심 JOB_EXIT_NEAR 안에서 렉 밖을 JOB_EXIT_YAW 안으로 보고 있을 때.
- 거리: 렉 나오기(job_exit)와 같다 — 렉 깊이/2 + 차체 반길이 + JOB_EXIT_CLEAR, 지금 나온 만큼 뺀다.
- 속도: 렉 나오기와 같은 상한(JOB_EXIT_V_MAX), 처음 · 끝은 천천히. 축 좌우 · 방향을 부드럽게 잡는다.
- 앞(차체 앞끝 0.30m, 차체 폭)에 장애물이면 서서 기다린다(_exit_front_blocked, 시간 한도는 늘린다).
- 다 나오면 충전소 나오기와 같이 _dispatch_after_out 으로 원래 목표에 넘긴다
  (설 때까지 기다리고, 경로 방향이 틀어졌으면 먼저 제자리에서 맞춘다).
- 정지 · 새 목표(nav_seq 바뀜) · 비상정지 · 수동 모드면 멈춘다.
"""
import math
import time

from geometry_msgs.msg import Twist


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RackCarryOutMixin:
    RCO_HZ = 20.0
    RCO_V_MIN = 0.03         # 첫 지령 [m/s]
    RCO_ACC_M = 0.5          # 나온 거리 1m 당 속도 증가 (0.03 + 0.5 x 나온 거리)
    RCO_DEC_K = 1.0          # 남은 거리 x 이 값 = 속도 상한 (끝에서 천천히)
    RCO_K_LAT = 1.5          # 축 좌우 1m 당 회전 [rad/s]
    RCO_K_YAW = 1.0
    RCO_W_MAX = 0.10
    RCO_S = 40.0             # 시간 한도 [s] (장애물로 기다린 시간은 뺀다)

    def _rco_axis(self, ro, c):
        """오돔 자세 ro(x, y, yaw) 를 렉 기준 c(중심 x, y, 나가는 방향) 로: (나온 거리, 좌우, 방향)."""
        dx, dy = ro[0] - c[0], ro[1] - c[1]
        ca, sa = math.cos(c[2]), math.sin(c[2])
        return dx * ca + dy * sa, -dx * sa + dy * ca, _wrap(ro[2] - c[2])

    def _rco_needed(self):
        """렉을 든 채 렉 자리에 있으면 {c, target, poi, cart}, 아니면 None."""
        if getattr(self, "lift", None) not in self.LIFT_LOADED:
            return None
        d = getattr(self, "_docked", None)
        if not d or d.get("c") is None:
            return None
        ro = self.tf_pose("odom")
        if ro is None:
            return None
        cx, cy, cyaw = d["c"]
        # 렉 축은 90도 주기로 접혀 있다 — 로봇 머리에 가장 가까운 것이 나가는 쪽
        k = round(_wrap(ro["yaw"] - cyaw) / (math.pi / 2))
        a = _wrap(cyaw + k * math.pi / 2)
        s, e, th = self._rco_axis((ro["x"], ro["y"], ro["yaw"]), (cx, cy, a))
        if math.hypot(s, e) > self.JOB_EXIT_NEAR or abs(th) > self.JOB_EXIT_YAW:
            return None
        try:
            depth = float(self._cart_spec(d.get("cart")).get("depth") or 0.0)
        except (TypeError, ValueError, AttributeError):
            depth = 0.0
        return {"c": (cx, cy, a), "target": depth / 2.0 + self.JOB_HALF_L + self.JOB_EXIT_CLEAR,
                "poi": d.get("poi"), "cart": d.get("cart"), "s0": s}

    def _rco_start(self, info, g, seq, x, y, yaw, depart):
        lv = getattr(self, "rco", {})
        if lv.get("state") == "leaving":
            lv["pending"] = (g, seq, x, y, yaw, depart)
            self.get_logger().info("렉 든 채 나오는 중 — 목표만 바꿈 (%.2f, %.2f)" % (x, y))
            return
        self.rco = {"state": "leaving", "pending": (g, seq, x, y, yaw, depart),
                    "c": info["c"], "target": info["target"], "t0": time.time(),
                    "block_t": None, "poi": info.get("poi")}
        self.nav_msg = "렉을 든 채 빠져나오는 중"
        if hasattr(self, "_carry_learn_reset"):
            self._carry_learn_reset()              # 나오는 동안 렉 바깥을 잰다 (RackCarryBodyMixin)
        if getattr(self, "_rco_timer", None) is None:
            self._rco_timer = self.create_timer(1.0 / self.RCO_HZ, self._rco_tick)
        self.get_logger().info("렉(%s)을 든 채 축 따라 %.0fmm 곧게 나간 뒤 (%.2f, %.2f) 로 출발"
                               % (info.get("poi"), (info["target"] - info["s0"]) * 1000, x, y))

    def _rco_stop_timer(self):
        t = getattr(self, "_rco_timer", None)
        if t is not None:
            self.destroy_timer(t)
            self._rco_timer = None

    def _rco_end(self, state, msg=None, warn=False):
        self.rco["state"] = state
        self._rco_stop_timer()
        self._pub_zero()
        if msg:
            self.nav_state, self.nav_msg = "failed", msg
            (self.get_logger().warn if warn else self.get_logger().info)(msg)

    def rco_cancel(self):
        if getattr(self, "rco", {}).get("state") != "leaving":
            return False
        self._rco_end("canceled")
        self.get_logger().info("렉 든 채 나오기 멈춤")
        return True

    def _rco_tick(self):
        lv = getattr(self, "rco", {})
        if lv.get("state") != "leaving":
            self._rco_stop_timer()
            return
        g, seq, x, y, yaw, depart = lv["pending"]
        if getattr(self, "nav_seq", None) != seq or self.estop or self.control_mode != "auto":
            self._rco_end("canceled")
            return
        ro = self.tf_pose("odom")
        if ro is None:
            self._rco_end("failed", "렉을 든 채 나오지 못했습니다 (위치 모름)", warn=True)
            return
        s, e, th = self._rco_axis((ro["x"], ro["y"], ro["yaw"]), lv["c"])
        remain = lv["target"] - s
        now = time.time()
        if remain <= 0.005:
            lv["state"] = "done"
            self._rco_stop_timer()
            self._pub_zero()
            self.get_logger().info("렉 든 채 %.0fmm 나옴 (축 좌우 %+.0fmm, 방향 %+.1f도) — 목표로 출발"
                                   % (s * 1000, e * 1000, math.degrees(th)))
            if hasattr(self, "_carry_learn_finish"):
                self._carry_learn_finish()
            self._dispatch_after_out(g, seq, x, y, yaw, depart)
            return
        if now - lv["t0"] > self.RCO_S:
            self._rco_end("failed", "렉을 든 채 나오지 못했습니다 (시간 초과)", warn=True)
            return
        if self._exit_front_blocked():
            lv["block_t"] = lv["block_t"] or now
            lv["t0"] += 1.0 / self.RCO_HZ
            self.nav_msg = "렉을 든 채 나오는 중 — 앞에 장애물, 기다림"
            self._pub_zero()
            return
        lv["block_t"] = None
        if hasattr(self, "_carry_learn_add"):
            self._carry_learn_add(ro)
        self.nav_msg = "렉을 든 채 빠져나오는 중"
        gone = max(0.0, s - (lv.get("s_start", s)))
        lv.setdefault("s_start", s)
        v = min(self.JOB_EXIT_V_MAX, self.RCO_V_MIN + gone * self.RCO_ACC_M,
                max(0.02, remain * self.RCO_DEC_K))
        w = max(-self.RCO_W_MAX, min(self.RCO_W_MAX, -self.RCO_K_LAT * e - self.RCO_K_YAW * th))
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_twist_free.publish(t)


# ------------------------------------------------------------------ 렉을 든 동안의 차체 (2026-12-04)
# 사용자: "렉을 들면 풋프린트를 그만큼 늘려야하지 않아? 안그래서 계속 멈칫하는거같아서".
# 16:21 2차 시나리오: 렉을 들고 3 에 닿은 뒤 1 로 떠날 때 0.3m 곧게 나와 돌려다 '회전할 공간 없음'
# 을 세 번(881 · 885 · 890초) 되풀이하고 실패. 함께 움직이는 렉 다리가 라이다에 보여 늘 '돌면 닿는
# 자리' 에 있었고, 차체는 렉 없는 크기(±0.42 x ±0.153)로만 계산했다.
# - 리프트가 top 이 되는 순간 마지막 진입 기준(_docked, 오돔)으로 다리 4개의 로봇 기준 위치를 정한다.
#   렉은 로봇과 함께 움직이므로 그 뒤로 로봇 기준 위치는 그대로다.
# - /carry_legs (JSON, 남김 QoS) 로 내고 scan_merger 가 다리 CARRY_LEG_R 안 점을 뺀다 — SLAM · nav2 ·
#   충돌 감시 · 회전 판단이 모두 그 /scan 을 쓴다.
# - nav2 두 지도의 footprint 를 다리 바깥 CARRY_MARGIN 까지 넓힌다. 회전 · 직진 공간 판단(_body_LW)도.
# - bottom 이 되면 되돌린다. api_node 를 다시 띄워도 이어지게 파일에 남긴다(CARRY_FILE).
import json as _json
import os as _os

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def carry_geometry(robot, rack_c, width, depth, margin, half_l, half_w):
    """robot (x, y, yaw) · 렉 중심 rack_c (x, y, yaw) 같은 좌표계 -> 로봇 기준 다리 4개, 넓힌 반길이 · 반폭."""
    rx, ry, ryaw = robot
    cx, cy, cyaw = rack_c
    c, s = math.cos(ryaw), math.sin(ryaw)
    dx, dy = cx - rx, cy - ry
    fx, fy = dx * c + dy * s, -dx * s + dy * c          # 렉 중심 (로봇 기준)
    a = cyaw - ryaw
    ca, sa = math.cos(a), math.sin(a)
    legs = []
    for lx in (depth / 2.0, -depth / 2.0):
        for ly in (width / 2.0, -width / 2.0):
            legs.append((round(fx + lx * ca - ly * sa, 4), round(fy + lx * sa + ly * ca, 4)))
    L = max(half_l, max(abs(p[0]) for p in legs) + margin)
    W = max(half_w, max(abs(p[1]) for p in legs) + margin)
    return legs, round(L, 4), round(W, 4)


def footprint_str(L, W):
    return "[[%.3f, %.3f], [%.3f, %.3f], [%.3f, %.3f], [%.3f, %.3f]]" % (L, W, L, -W, -L, -W, -L, W)


class RackCarryBodyMixin:
    CARRY_LEG_R = 0.10        # scan_merger 가 다리 중심에서 이 안 점을 뺀다 (기둥 + 캐스터판 32.5mm + 추정 오차)
    # 2026-12-04 0.07 -> 판 32.5mm(JOB_PLATE_HALF, 09-23 실측) + 1cm. 사용자: "인식할때 쓴 실측값과 자동으로 잰 것
    #   2개를 다 쓰고 그 값에 1cm씩 더 여유줘서 움직여". 자동으로 잰 것은 _carry_learn_* (렉 들고 곧게 나올 때).
    CARRY_PAD = 0.01
    CARRY_MARGIN = 0.0325 + 0.01   # 다리 중심 -> 실측 바깥 끝 + 여유
    CARRY_LEARN_CELL = 0.03   # 자동 측정 칸
    CARRY_LEARN_FRAC = 0.6    # 함께 움직인 장 비율 (이 넘게 같은 칸에 보이면 렉)
    CARRY_LEARN_MAX = 0.25    # 실측 상자에서 한쪽으로 이만큼까지만 넓힌다
    CARRY_LEARN_MIN_M = 0.4   # 이만큼 움직인 동안의 장만 믿는다
    CARRY_NEAR = 0.35         # top 이 될 때 마지막 진입 기준 렉 중심이 이 안이어야 렉을 든 것으로 본다
    CARRY_FILE = _os.path.expanduser("~/.und_amr_carry.json")
    FOOTPRINT_NORMAL = None   # None = nav2.yaml 값 (JOB_HALF_L x JOB_HALF_W)

    def _carry_init(self):
        self._carry = None
        try:
            with open(self.CARRY_FILE, encoding="utf-8") as f:
                self._carry_saved = _json.load(f)
        except (OSError, ValueError):
            self._carry_saved = None
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._carry_pub = self.create_publisher(String, "/carry_legs", q)
        self._fp_cli = None
        self._fp_sent = None
        self._carry_publish()

    def _body_LW(self):
        """회전 · 직진 공간 판단에 쓸 반길이 · 반폭 (렉을 들면 넓힌 값)."""
        c = getattr(self, "_carry", None)
        if c:
            return c["L"], c["W"]
        return self.JOB_HALF_L, self.JOB_HALF_W

    def _carry_compute(self, lidar=True):
        """(1) 마지막 진입 기준(오돔) (2) 없거나 멀면 라이다로 로봇 밑에서 본 렉(지도) — 렉 나오기와 같은 순서."""
        d = getattr(self, "_docked", None)
        rack, ro, cart, poi = None, None, None, None
        if d and d.get("c") is not None:
            ro = self.tf_pose("odom")
            if ro is not None and math.hypot(ro["x"] - d["c"][0], ro["y"] - d["c"][1]) <= self.CARRY_NEAR:
                rack, cart, poi = d["c"], d.get("cart"), d.get("poi")
        if rack is None and lidar and hasattr(self, "_job_pick_near"):
            rm = self.tf_pose()
            q = None
            if rm is not None:
                try:
                    q = self._job_pick_near((rm["x"], rm["y"]), self.CARRY_NEAR)
                except Exception:                            # noqa: BLE001
                    q = None
            if q is not None:
                ro, rack, cart, poi = rm, (q["x"], q["y"], q["yaw"]), q.get("cart"), q.get("cart")
                self.get_logger().info("렉 다리: 진입 기준이 없어 라이다로 로봇 밑 렉(%s)을 씀" % cart)
        if rack is None:
            return None
        d = {"c": rack, "cart": cart, "poi": poi}
        try:
            spec = self._cart_spec(d.get("cart")) or {}
            w, dp = float(spec.get("width") or 0.0), float(spec.get("depth") or 0.0)
        except (TypeError, ValueError, AttributeError):
            return None
        if w <= 0.0 or dp <= 0.0:
            return None
        legs, L, W = carry_geometry((ro["x"], ro["y"], ro["yaw"]), d["c"], w, dp,
                                    self.CARRY_MARGIN, self.JOB_HALF_L, self.JOB_HALF_W)
        m = self.CARRY_MARGIN
        box = [round(min(p[0] for p in legs) - m, 4), round(max(p[0] for p in legs) + m, 4),
               round(min(p[1] for p in legs) - m, 4), round(max(p[1] for p in legs) + m, 4)]
        return {"legs": legs, "box": box, "spec_box": list(box), "L": L, "W": W, "r": self.CARRY_LEG_R,
                "cart": d.get("cart"), "poi": d.get("poi"), "t": time.time(), "learned": False}

    def _carry_on_lift(self, state):
        """리프트 상태가 올 때마다 (1초마다 같은 값도). top -> 렉 다리 정하기, bottom -> 풀기."""
        if state == "top" and getattr(self, "_carry", None) is None:
            c = self._carry_compute(lidar=False)   # (1) 마지막 진입 기준
            if c is None and getattr(self, "_carry_saved", None):
                c = self._carry_saved              # (2) api_node 를 다시 띄웠을 때 (리프트는 그대로 위)
                self.get_logger().info("렉 든 상태 이어 받음: %s" % c.get("poi"))
            if c is None:
                c = self._carry_compute()          # (3) 라이다로 로봇 밑 렉
            if c is not None:
                self._carry_set(c)
            elif not getattr(self, "_carry_warned", False):
                self._carry_warned = True
                self.get_logger().warn("리프트가 위인데 마지막 진입한 렉 자리가 아님 — 렉 다리를 모름 (차체 그대로)")
        elif state == "bottom":
            self._carry_warned = False
            if getattr(self, "_carry", None) is not None or getattr(self, "_carry_saved", None):
                self._carry_set(None)
        self._fp_check()

    def _carry_set(self, c):
        self._carry = c
        self._carry_saved = c
        try:
            if c is None:
                if _os.path.exists(self.CARRY_FILE):
                    _os.remove(self.CARRY_FILE)
            else:
                with open(self.CARRY_FILE, "w", encoding="utf-8") as f:
                    _json.dump(c, f, ensure_ascii=False)
        except OSError:
            pass
        self._carry_publish()
        self._fp_sent = None                   # 새 footprint 를 nav2 에 보낸다
        if c is None:
            self.get_logger().info("렉 내림 — 차체 크기 되돌림 (±%.3f x ±%.3f), 렉 다리 빼기 끔"
                                   % (self.JOB_HALF_L, self.JOB_HALF_W))
        else:
            self.get_logger().info("렉 듦(%s) — 차체 ±%.3f x ±%.3f, 렉 다리 %s 를 스캔에서 뺌"
                                   % (c.get("poi"), c["L"], c["W"],
                                      " ".join("(%+.2f,%+.2f)" % tuple(p) for p in c["legs"])))

    def _carry_publish(self):
        c = getattr(self, "_carry", None)
        msg = String()
        # ⚠ 2026-12-04 빼는 상자 = nav2 footprint 와 같은 사각형 (±L x ±W). 사용자: "풋프린트 늘리면 그안 장애물
        #   다 무시되어야하는데 계속 인식 되잖아". 6차: 렉 상자(x -0.49~+0.26)와 footprint(±0.49 x ±0.261)를
        #   따로 두어 앞 왼쪽 캐스터판 끝 (+0.27, +0.24) 가 footprint 안 · 상자 밖에 남았다 -> nav2 가 '차체 안
        #   장애물' 로 보고 계속 못 감.
        box = [-c["L"], c["L"], -c["W"], c["W"]] if c else None
        msg.data = _json.dumps({"legs": c["legs"] if c else [], "r": self.CARRY_LEG_R, "box": box,
                                "cart": c.get("cart") if c else None})
        self._carry_pub.publish(msg)

    def _fp_check(self):
        """nav2 두 지도에 지금 차체 크기가 들어가 있게 한다 (nav2 를 다시 띄우면 또 보낸다)."""
        if not self.nav_cli.server_is_ready():
            self._fp_sent = None
            return
        L, W = self._body_LW()
        want = footprint_str(L, W)
        if self._fp_sent == want:
            return
        if self._fp_cli is None:
            self._fp_cli = [self.create_client(SetParameters, n + "/set_parameters")
                            for n in ("/local_costmap/local_costmap", "/global_costmap/global_costmap")]
        if not all(c.service_is_ready() for c in self._fp_cli):
            return
        p = Parameter(name="footprint", value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                             string_value=want))
        for c in self._fp_cli:
            req = SetParameters.Request()
            req.parameters = [p]
            c.call_async(req)
        self._fp_sent = want
        self.get_logger().info("nav2 차체 크기: %s" % want)

    # ------------------------------------------------------------ 자동 측정 (렉 들고 곧게 나오는 동안)
    def _carry_learn_reset(self):
        self._cl = {"n": 0, "cells": {}, "x0": None, "last": None}

    def _carry_learn_add(self, ro):
        """rco 한 주기: 최신 /scan(실측 상자 안은 이미 빠짐)의 로봇 기준 점을 칸으로 센다."""
        c = getattr(self, "_carry", None)
        cl = getattr(self, "_cl", None)
        if not c or cl is None:
            return
        with self.lock:
            m = self.scan
        if m is None:
            return
        st = (m.header.stamp.sec, m.header.stamp.nanosec)
        if st == cl["last"]:
            return
        cl["last"] = st
        if cl["x0"] is None:
            cl["x0"] = (ro["x"], ro["y"])
        if math.hypot(ro["x"] - cl["x0"][0], ro["y"] - cl["x0"][1]) < 0.05:
            return                                 # 아직 안 움직였다 (서 있으면 벽도 '함께' 보인다)
        import numpy as np
        r = np.asarray(m.ranges, dtype=float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min)
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])          # laser = base_footprint (x, y)
        b, g = c["spec_box"], self.CARRY_LEARN_MAX
        k = (x > b[0] - g) & (x < b[1] + g) & (y > b[2] - g) & (y < b[3] + g)
        cs = self.CARRY_LEARN_CELL
        for cell in set(zip(np.floor(x[k] / cs).astype(int).tolist(), np.floor(y[k] / cs).astype(int).tolist())):
            cl["cells"][cell] = cl["cells"].get(cell, 0) + 1
        cl["n"] += 1
        cl["moved"] = math.hypot(ro["x"] - cl["x0"][0], ro["y"] - cl["x0"][1])

    def _carry_learn_finish(self):
        """함께 움직인 칸으로 상자를 넓힌다 (+CARRY_PAD). 벽처럼 길게 이어진 쪽은 버린다."""
        c = getattr(self, "_carry", None)
        cl = getattr(self, "_cl", None)
        self._cl = None
        if not c or not cl or cl["n"] < 5 or cl.get("moved", 0.0) < self.CARRY_LEARN_MIN_M:
            return
        cs, b = self.CARRY_LEARN_CELL, c["spec_box"]
        pts = [((i + 0.5) * cs, (j + 0.5) * cs) for (i, j), k in cl["cells"].items()
               if k >= self.CARRY_LEARN_FRAC * cl["n"]]
        depth = b[1] - b[0]
        # 옆(상자 폭 밖)은 앞뒤 끝까지 포함해 세야 나란한 벽의 길이가 보인다. 앞 · 뒤는 상자 폭 안만.
        sides = {"왼쪽": [p for p in pts if p[1] > b[3]], "오른쪽": [p for p in pts if p[1] < b[2]],
                 "앞": [p for p in pts if p[0] > b[1] and b[2] <= p[1] <= b[3]],
                 "뒤": [p for p in pts if p[0] < b[0] and b[2] <= p[1] <= b[3]]}
        box = list(b)
        notes = []
        for name, q in sides.items():
            if not q:
                continue
            if name in ("왼쪽", "오른쪽"):
                span = max(p[0] for p in q) - min(p[0] for p in q)
                if span > depth + 0.10:            # 렉보다 길게 이어짐 = 나란한 벽
                    notes.append("%s %d칸 버림(%.2fm 이어짐, 벽)" % (name, len(q), span))
                    continue
            pad = self.CARRY_PAD + cs / 2.0
            if name == "앞":
                box[1] = max(box[1], max(p[0] for p in q) + pad)
            elif name == "뒤":
                box[0] = min(box[0], min(p[0] for p in q) - pad)
            else:                                   # 옆 점이 앞뒤로 삐져나왔으면 그만큼 길이도
                if name == "왼쪽":
                    box[3] = max(box[3], max(p[1] for p in q) + pad)
                else:
                    box[2] = min(box[2], min(p[1] for p in q) - pad)
                box[0] = min(box[0], min(p[0] for p in q) - pad)
                box[1] = max(box[1], max(p[0] for p in q) + pad)
            notes.append("%s %d칸" % (name, len(q)))
        box = [round(v, 4) for v in box]
        self.get_logger().info("렉 바깥 자동 측정 (%d장, %.2fm): %s -> 상자 x %+.3f~%+.3f y %+.3f~%+.3f"
                               % (cl["n"], cl["moved"], ", ".join(notes) or "실측 상자 밖 점 없음",
                                  box[0], box[1], box[2], box[3]))
        if box != c["box"]:
            c2 = dict(c, box=box, learned=True,
                      L=round(max(self.JOB_HALF_L, abs(box[0]), abs(box[1])), 4),
                      W=round(max(self.JOB_HALF_W, abs(box[2]), abs(box[3])), 4))
            self._carry_set(c2)
