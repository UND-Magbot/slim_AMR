#!/usr/bin/env python3
"""라이다 2대(앞 왼쪽 · 뒤 오른쪽)를 360도 스캔 하나로 합친다 (2026-10-26).

  /scan_front (laser_front) + /scan_rear (laser_rear)  ->  /scan (laser)

'laser' 프레임은 구동축 바로 위, 스캔면 높이, 정면이 0도인 가상 라이다다(URDF).
SLAM · nav2 · api_node · cart_detector 는 예전처럼 /scan 하나와 그 frame_id 를 쓴다.

- 두 라이다 장착 위치 · 방향은 TF(URDF)에서 읽는다. 값은 tools/lidar_calib.py 로 쟀다.
- 두 스캔은 찍힌 시각이 최대 한 바퀴(0.067초) 다르다. 그 사이 로봇이 움직인 만큼은
  odom -> base_footprint TF 로 맞춘다 (0.4 m/s 면 27mm). 못 구하면 그대로 합친다.
- 차체 외곽(+여유) 안쪽 점, 각 라이다 바로 옆 점(거치대)은 버린다 — 자기 몸을
  장애물로 보면 nav2 가 출발을 못 하고 위치 추정이 차체 점에 끌린다(사용자 지적).
- 앞 스캔이 들어올 때마다 낸다. 뒤 스캔이 끊기면 앞 것만, 앞이 끊기면 뒤 것으로 낸다.
- 비스듬히 스친 점(그림자 · 가장자리 혼합 반사)을 버린다 — laser_filters ScanShadowsFilter 와
  같은 식. ⚠ 2026-10-26: 앞 라이다가 차체 앞면을 스치듯 보는 방향(로봇 오른쪽 앞 0.5m)에
  30장 중 3~26% 만 나타나는 점이 찍혀, RPP 가 '앞에 충돌' 148번으로 멈췄다(사용자: "쓰레기값
  때매 이동 못함"). 녹화한 스캔으로 5도 기준이 깜빡이는 점을 99~100% 지우고, 차체 밖 늘 보이는
  점은 9~11% (벽을 아주 비스듬히 본 가장자리) 만 잃었다.
- 각 라이다 바로 뒤쪽(센서 기준 180도 ± blind_half_deg) blind_range 안의 점을 버린다 — 차체를
  가로질러 반대편 옆을 보는 방향이다. ⚠ 2026-10-27 · 10-30 같은 점: 앞 라이다 센서각 +170~171도,
  거리 0.33~0.40m (로봇 오른쪽 앞, 차체 옆 3~9cm). 서 있어도 15~72% 찍혀 RPP 가 '앞에 충돌'로
  출발을 못 하거나 지도에 빨간 점으로 보였다(사용자: "이런식으로 이상한 장애물 점도 생김").
  body_margin 을 넓히자 점이 조금 바깥으로 옮겨 갔을 뿐이다. 이 방향 가까운 곳은 반대 모서리
  라이다가 바로 앞에서 본다. 먼 점(벽)은 그대로 둔다 — 차체 아래가 이 높이에서 뚫려 있어
  뒤 라이다가 차체 길이를 지나 4.5m 앞 벽까지 정상으로 본다(2026-10-30 확인).
- 2026-12-04 렉을 들고 있으면 api_node 가 /carry_legs 로 알려 주는 렉 다리(로봇 기준) 둘레 r 안 점을
  뺀다 — 함께 움직이는 다리가 장애물로 보여 '회전할 공간 없음'으로 멈췄다 (api_node rack_carry.py).
  'laser' 는 base_footprint 와 같은 자리 · 방향이라(URDF, z 만 0.204) 그대로 쓴다.
"""
import math

import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import json
from sensor_msgs.msg import LaserScan


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


class ScanMerger(Node):
    def __init__(self):
        super().__init__("scan_merger")
        g = self.declare_parameter
        g("front_topic", "/scan_front")
        g("rear_topic", "/scan_rear")
        g("out_topic", "/scan")
        g("out_frame", "laser")
        g("base_frame", "base_footprint")
        g("odom_frame", "odom")
        g("bins", 2400)                 # 0.15도 — 라이다 한 대와 같은 간격
        g("range_min", 0.05)
        g("range_max", 40.0)
        # 차체 외곽 (base_footprint 기준) + 여유. URDF base_len/base_wid, 구동축 = 정중앙.
        # 2026-12-04 새 차체 ±0.420 x ±0.153 (nav2 footprint 와 같게, 예전 0.43675 / 0.1644)
        g("body_front", 0.420)
        g("body_rear", 0.420)
        g("body_half_width", 0.153)
        # ⚠ 2026-10-27 14:25: 8시간 왕복 중 앞 라이다에 차체 오른쪽 옆 3cm(축 앞 0.36m,
        #   y -0.19~-0.20)에 늘 붙어 다니는 점이 생겨 RPP '앞에 충돌'로 출발 못 함
        #   (사용자: "오른쪽 앞에 점때매 출발 못해"). 0.02 -> 0.045. 차체 4.5cm 안은
        #   nav2 외곽(0.165)으로도 어차피 지나갈 수 없는 거리다.
        g("body_margin", 0.045)
        # ⚠ 2026-12-04: 뒤쪽은 따로 0.01. 0.045 로 자르면 충전소에 붙어 있을 때 V 홈(깊이 83mm)의
        #   입구 45mm 가 잘려 나가 charger_detect 가 못 찾는다 → 기동 때 충전소 확인이 실패해
        #   SLAM 이 옆으로 30cm 틀어진 채 남았다. 뒤 라이다 원본으로 시험: 자르는 선이 뒤끝 +0.02m
        #   안쪽이면 인식, +0.03m 부터 못 찾음. 0.045 는 앞쪽 옆 유령 점(위) 때문이라 뒤에는 필요 없다.
        g("body_margin_rear", 0.01)
        g("mount_radius", 0.08)        # 라이다 바로 옆 (거치대) 버림
        g("blind_half_deg", 15.0)       # 라이다 바로 뒤(센서 180도) ± 이만큼, blind_range 안 버림
        g("blind_range", 0.60)
        g("max_age", 0.20)              # 이보다 오래된 다른 쪽 스캔은 안 합친다
        g("shadow_min_angle", 5.0)      # 도. 이웃 점과 이은 선이 빔과 이보다 나란하면 버림
        g("shadow_window", 3)
        g("shadow_max_range", 5.0)      # 이 안쪽 점에만 (장애물 판단에 쓰이는 거리)
        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.front_topic, self.rear_topic = p("front_topic"), p("rear_topic")
        self.out_frame, self.base_frame, self.odom_frame = p("out_frame"), p("base_frame"), p("odom_frame")
        self.bins = int(p("bins"))
        self.rmin, self.rmax = float(p("range_min")), float(p("range_max"))
        m = float(p("body_margin"))
        self.box = (-(float(p("body_rear")) + float(p("body_margin_rear"))), float(p("body_front")) + m,
                    float(p("body_half_width")) + m)
        self.mount_r = float(p("mount_radius"))
        self.blind_half = math.radians(float(p("blind_half_deg")))
        self.blind_r = float(p("blind_range"))
        self.max_age = float(p("max_age"))
        self.sh_min = math.radians(float(p("shadow_min_angle")))
        self.sh_win = int(p("shadow_window"))
        self.sh_rmax = float(p("shadow_max_range"))

        self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        tf2_ros.TransformListener(self.tf, self)
        self.ext = {}                   # frame -> (x, y, yaw) in out_frame (2D)
        self.last = {"front": None, "rear": None}
        self.pub = self.create_publisher(LaserScan, p("out_topic"), 10)
        self.create_subscription(LaserScan, self.front_topic,
                                 lambda m: self.on_scan("front", m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.rear_topic,
                                 lambda m: self.on_scan("rear", m), qos_profile_sensor_data)
        self._warned = set()
        self.legs = np.zeros((0, 2))       # 들고 있는 렉 다리 (로봇 기준), 2026-12-04
        self.leg_r = 0.10
        self.carry_box = None              # 들고 있는 렉 바깥 상자 [x0, x1, y0, y1] (있으면 이것으로 뺀다)
        # 2026-12-04 들고 있는 렉 다리 뒤 그림자: 라이다에서 다리를 스치거나 가린 빔의 점을 뺀다.
        #   사용자: "렉을 들면 장애물이 생겨" (실제 물체 없음). 앞 라이다(0.354, +0.115) 빔이 앞 왼쪽 다리
        #   (0.22, +0.21) 가장자리를 3.3cm 차이로 스쳐 센서 거리 0.38~0.48m 에 3초 1321점(크롬 다리 혼합 반사).
        #   3차의 (-0.33,-0.44) (-0.13,+0.33) 도 같은 식(뒤 라이다 - 뒤 오른쪽 다리, 앞 라이다 - 앞 왼쪽 다리).
        #   배경 거리에 따라 자리가 바뀌어 '함께 움직이는 점' 자동 측정에는 안 잡혔다.
        self.leg_shadow_w = 0.06           # 다리 중심 ~ 빔 거리 이 안이면 [m]
        self.leg_shadow_len = 0.8          # 다리 뒤 이 거리까지 [m]
        self.create_subscription(String, "/carry_legs", self.on_legs,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_logger().info("%s + %s -> %s (%s)" % (self.front_topic, self.rear_topic,
                                                        p("out_topic"), self.out_frame))

    def warn_once(self, key, msg):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(msg)

    def on_legs(self, m):
        try:
            d = json.loads(m.data)
            legs = np.asarray(d.get("legs") or [], dtype=float).reshape(-1, 2)
            r = float(d.get("r", 0.10))
            box = d.get("box")
            box = [float(v) for v in box] if box and len(legs) else None
            cart = d.get("cart")
        except (ValueError, TypeError):
            return
        if not len(legs) or box is None:
            self.ghost_reset(clear_mask=True)           # 렉을 내리면 배운 가짜 점도 지운다
            self.g_cart = None
        elif cart and cart != getattr(self, "g_cart", None):
            self.ghost_reset(clear_mask=True)
            self.g_cart = cart
            self.g_mask = self.ghost_load(cart)         # 같은 렉에서 전에 배운 칸은 들자마자 뺀다
            if self.g_mask:
                self.get_logger().info("렉(%s) 가짜 점 칸 %d개 불러옴" % (cart, len(self.g_mask)))
        self.legs, self.leg_r, self.carry_box = legs, r, box
        if box:
            self.get_logger().info("렉 빼기: 상자 x %+.3f~%+.3f y %+.3f~%+.3f" % tuple(box))
        else:
            self.get_logger().info("렉 다리 빼기: %s" % ("끔" if not len(legs) else
                                   " ".join("(%+.2f,%+.2f)" % tuple(p) for p in legs) + " r %.2f" % r))

    # ------------------------------------------------------------ 렉을 든 동안 생기는 가짜 점 (2026-12-04)
    # 사용자: "렉을 들면 장애물이 생겨" (그 자리에 실제 물체 없음, 지도에도 없음). 앞 라이다가 로봇 왼쪽
    # (+0.06~+0.10, +0.40~+0.46) 에 센서 거리 0.38~0.48m 로 3초 1321점 — 렉 다리 · 캐스터(크롬) 반사로 보인다.
    # 다리 중심에서 빔까지 8.7~10.5cm 라 다리 그림자(leg_shadow, 6cm)로는 안 잡히고, 그림자를 그만큼 넓히면
    # 앞 라이다 바로 옆이라 84도를 지운다. 대신: 렉을 든 동안 로봇이 움직여도 로봇 기준 같은 칸에 늘 있는
    # 점 = 렉이 만든 가짜 -> 그 칸을 뺀다. footprint 는 키우지 않는다(0.94m 폭이 되면 못 다닌다).
    GHOST_CELL = 0.04
    GHOST_MARGIN = 0.35        # 렉 상자 바깥 이 안만 본다
    GHOST_MOVE = 0.5           # 이만큼 움직인(회전은 0.3m/rad 로 셈) 창마다 판단
    GHOST_FRAC = 0.8           # 그 창의 장 중 이 비율 넘게 같은 칸에 보이면 가짜
    GHOST_WALL = 0.5           # 한쪽 옆으로 이보다 길게 이어지면 나란한 벽 — 빼지 않는다
    GHOST_LEG_R = 0.30         # 다리 중심에서 이 안 칸만 가짜로 배운다

    GHOST_FILE = __import__("os").path.expanduser("~/.und_amr_ghost.json")
    GHOST_MAX = 80             # 렉 하나에 이 칸 수까지만 남긴다

    def ghost_load(self, cart):
        try:
            with open(self.GHOST_FILE, encoding="utf-8") as f:
                return {tuple(c) for c in json.load(f).get(cart, [])}
        except (OSError, ValueError, TypeError):
            return set()

    def ghost_save(self):
        cart = getattr(self, "g_cart", None)
        if not cart:
            return
        try:
            with open(self.GHOST_FILE, encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
        d[cart] = sorted(self.g_mask)[:self.GHOST_MAX]
        try:
            with open(self.GHOST_FILE, "w", encoding="utf-8") as f:
                json.dump(d, f)
        except OSError:
            pass

    def ghost_reset(self, clear_mask=False):
        self.g_counts, self.g_frames, self.g_move, self.g_last = {}, 0, 0.0, None
        if clear_mask:
            if getattr(self, "g_mask", None):
                self.get_logger().info("렉 가짜 점 칸 %d개 지움" % len(self.g_mask))
            self.g_mask = set()

    def ghost_learn(self, P, stamp, pose=None):
        if not hasattr(self, "g_counts"):
            self.ghost_reset(clear_mask=True)
        pose = pose if pose is not None else self.base_pose(stamp)
        if pose is None:
            return
        if self.g_last is not None:
            dyaw = math.atan2(math.sin(pose[2] - self.g_last[2]), math.cos(pose[2] - self.g_last[2]))
            self.g_move += math.hypot(pose[0] - self.g_last[0], pose[1] - self.g_last[1]) + 0.3 * abs(dyaw)
        self.g_last = pose
        b, g, c = self.carry_box, self.GHOST_MARGIN, self.GHOST_CELL
        if len(P):
            k = (P[:, 0] > b[0] - g) & (P[:, 0] < b[1] + g) & (P[:, 1] > b[2] - g) & (P[:, 1] < b[3] + g)
            # 점은 칸 경계를 오가며 흔들린다(실측: 4cm 칸 한 곳에 80% 넘게 머문 칸 0개) — 이웃 칸까지 센다
            base = set(map(tuple, np.floor(P[k] / c).astype(int).tolist()))
            for cell in {(x + dx, y + dy) for x, y in base for dx in (-1, 0, 1) for dy in (-1, 0, 1)}:
                self.g_counts[cell] = self.g_counts.get(cell, 0) + 1
        self.g_frames += 1
        if self.g_move < self.GHOST_MOVE:
            return
        hot = [cell for cell, n in self.g_counts.items() if n >= self.GHOST_FRAC * self.g_frames]
        # ⚠ 다리 둘레 GHOST_LEG_R 안 칸만. 8차(17:15) 에 다리에서 먼 (+0.62,+0.58) (+0.70,-0.50) 까지 배워
        #   그 자리 진짜 장애물을 못 볼 뻔했다. 실측 가짜 점은 모두 다리에서 0.21~0.27m 였다.
        legs = getattr(self, "legs", None)
        if legs is not None and len(legs):
            hot = [h for h in hot if np.min(np.hypot(legs[:, 0] - (h[0] + 0.5) * c,
                                                     legs[:, 1] - (h[1] + 0.5) * c)) <= self.GHOST_LEG_R]
        new = []
        for side in (1, -1):                           # 왼쪽 / 오른쪽 옆 칸이 길게 이어지면 벽
            q = [h for h in hot if side * (h[1] + 0.5) * c > (b[3] if side > 0 else -b[2])]
            if q and (max(h[0] for h in q) - min(h[0] for h in q) + 1) * c > self.GHOST_WALL:
                hot = [h for h in hot if h not in q]
        for h in hot:
            if h not in self.g_mask:
                new.append(h)
                self.g_mask.add(h)
        if new and len(self.g_mask) <= self.GHOST_MAX:
            self.ghost_save()
        if new:
            self.get_logger().info("렉 가짜 점 칸 %d개 더함 (%d장, %.2fm): %s" % (
                len(new), self.g_frames, self.g_move,
                " ".join("(%+.2f,%+.2f)" % ((x + 0.5) * c, (y + 0.5) * c) for x, y in new[:8])))
        self.ghost_reset()

    def ghost_drop(self, P):
        m = getattr(self, "g_mask", None)
        if not m or not len(P):
            return P
        c = self.GHOST_CELL
        C = np.floor(P / c).astype(int)
        bad = np.zeros(len(P), dtype=bool)
        for dx in (-1, 0, 1):                          # 이웃 칸까지 (가짜 점이 칸 경계에서 흔들림)
            for dy in (-1, 0, 1):
                bad |= np.array([(int(x) + dx, int(y) + dy) in m for x, y in C])
        return P[~bad]

    def drop_legs(self, P):
        """들고 있는 렉 다리 둘레 leg_r 안 점을 뺀다."""
        if not len(self.legs) or not len(P):
            return P
        b = getattr(self, "carry_box", None)
        if b:                              # 2026-12-04 렉 바깥 상자 안 점 = 렉 자신 (판 · 선반 · 캐스터)
            return P[~((P[:, 0] > b[0]) & (P[:, 0] < b[1]) & (P[:, 1] > b[2]) & (P[:, 1] < b[3]))]
        d2 = ((P[:, None, :] - self.legs[None, :, :]) ** 2).sum(-1)
        return P[(d2 > self.leg_r ** 2).all(1)]

    # ------------------------------------------------------------ 좌표
    def extrinsic(self, frame):
        """그 라이다 프레임의 out_frame 기준 2D 자세 (고정이라 한 번만 읽는다)."""
        if frame not in self.ext:
            try:
                t = self.tf.lookup_transform(self.out_frame, frame, Time())
            except tf2_ros.TransformException:
                return None
            self.ext[frame] = (t.transform.translation.x, t.transform.translation.y,
                               yaw_of(t.transform.rotation))
        return self.ext[frame]

    def base_pose(self, st):
        try:
            t = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time.from_msg(st),
                                         timeout=Duration(seconds=0.0))
        except tf2_ros.TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))

    def points(self, m):
        """스캔 -> out_frame 기준 점 (N, 2). 몸체 · 거치대 점은 뺀다."""
        ex = self.extrinsic(m.header.frame_id)
        if ex is None:
            self.warn_once("tf" + m.header.frame_id,
                           "%s -> %s TF 가 아직 없다" % (m.header.frame_id, self.out_frame))
            return None
        r = np.asarray(m.ranges, dtype=float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > max(self.rmin, m.range_min)) & (r < min(self.rmax, m.range_max))
        ok &= r > self.mount_r
        back = np.abs(np.angle(np.exp(1j * (a - math.pi))))   # 센서 180도에서 떨어진 각
        ok &= ~((back < self.blind_half) & (r < self.blind_r))
        ok &= ~self.shadows(np.where(ok, r, np.inf), m.angle_increment)
        r, a = r[ok], a[ok]
        lx, ly, lyaw = ex
        x = lx + r * np.cos(a + lyaw)
        y = ly + r * np.sin(a + lyaw)
        x0, x1, hw = self.box
        body = (x > x0) & (x < x1) & (np.abs(y) < hw)
        body |= self.leg_shadow(lx, ly, x, y, r)
        return np.stack([x[~body], y[~body]], 1)

    def leg_shadow(self, lx, ly, x, y, r):
        """들고 있는 렉 다리를 스치거나 다리 뒤로 지나간 빔의 점 (라이다 (lx, ly) 기준). 렉 없으면 모두 False."""
        out = np.zeros(len(x), dtype=bool)
        legs = getattr(self, "legs", None)
        if legs is None or not len(legs) or not len(x):
            return out
        px, py = x - lx, y - ly
        for gx, gy in legs:
            dx, dy = gx - lx, gy - ly
            d = math.hypot(dx, dy)
            if d < 1e-3:
                continue
            t = (px * dx + py * dy) / d                  # 빔 방향으로 다리까지 투영
            perp = np.abs(px * dy - py * dx) / d         # 다리 중심 ~ 빔
            out |= (t > d - getattr(self, "leg_shadow_w", 0.06)) & (perp < getattr(self, "leg_shadow_w", 0.06)) \
                & (r < d + getattr(self, "leg_shadow_len", 0.8))
        return out

    def shadows(self, r, inc):
        """비스듬히 스친 점 (그림자 · 혼합 반사). 이웃(±window 칸) 점과 이은 선이 빔 방향과
        shadow_min_angle 보다 나란하면 두 점 다 버린다. 360도 스캔이라 끝은 이어 붙인다."""
        bad = np.zeros(len(r), dtype=bool)
        fin = np.isfinite(r)
        rr = np.where(fin, r, 1.0e6)          # inf - inf 경고 없이
        for k in range(1, self.sh_win + 1):
            r2 = np.roll(rr, -k)
            ok = fin & np.roll(fin, -k) & ((rr < self.sh_rmax) | (r2 < self.sh_rmax))
            dth = k * inc
            ang = np.abs(np.arctan2(np.where(ok, r2, 0.0) * math.sin(dth),
                                    np.where(ok, rr - r2 * math.cos(dth), 1.0)))
            ang = np.minimum(ang, math.pi - ang)
            sh = ok & (ang < self.sh_min)
            bad |= sh
            bad |= np.roll(sh, k)
        return bad

    # ------------------------------------------------------------ 합치기
    def on_scan(self, which, m):
        self.last[which] = m
        other = self.last["rear" if which == "front" else "front"]
        if which == "rear" and self.last["front"] is not None and \
                stamp_s(m.header.stamp) - stamp_s(self.last["front"].header.stamp) < self.max_age:
            return                      # 앞 스캔이 살아 있으면 앞 스캔 때 낸다
        pts = self.points(m)
        if pts is None:
            return
        parts = [pts]
        if other is not None:
            age = stamp_s(m.header.stamp) - stamp_s(other.header.stamp)
            if abs(age) <= self.max_age:
                q = self.points(other)
                if q is not None:
                    parts.append(self.move(q, other.header.stamp, m.header.stamp))
            else:
                self.warn_once("stale" + which,
                               "%s 스캔이 %.2f초 늦다 — 한 대만으로 낸다" % (
                                   "뒤" if which == "front" else "앞", age))
        else:
            self.warn_once("none" + which, "%s 스캔이 아직 없다 — 한 대만으로 낸다" % (
                "뒤" if which == "front" else "앞"))
        P = self.drop_legs(np.concatenate(parts, 0))
        if getattr(self, "carry_box", None):
            self.ghost_learn(P, m.header.stamp)
            P = self.ghost_drop(P)
        self.publish(P, m.header.stamp)

    def move(self, q, st_from, st_to):
        """st_from 에 찍은 점을 st_to 의 로봇 자리 기준으로 (그 사이 움직인 만큼)."""
        p0, p1 = self.base_pose(st_from), self.base_pose(st_to)
        if p0 is None or p1 is None:
            return q
        dx, dy = p0[0] - p1[0], p0[1] - p1[1]
        c1, s1 = math.cos(-p1[2]), math.sin(-p1[2])
        tx, ty = c1 * dx - s1 * dy, s1 * dx + c1 * dy
        dth = p0[2] - p1[2]
        c, s = math.cos(dth), math.sin(dth)
        return np.stack([tx + c * q[:, 0] - s * q[:, 1], ty + s * q[:, 0] + c * q[:, 1]], 1)

    def publish(self, pts, stamp):
        n = self.bins
        inc = 2.0 * math.pi / n
        out = np.full(n, np.inf, dtype=np.float32)
        if len(pts):
            r = np.hypot(pts[:, 0], pts[:, 1])
            a = np.arctan2(pts[:, 1], pts[:, 0])
            k = np.clip(((a + math.pi) / inc).astype(int), 0, n - 1)
            np.minimum.at(out, k, r.astype(np.float32))
        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = self.out_frame
        msg.angle_min = -math.pi
        msg.angle_max = math.pi - inc
        msg.angle_increment = inc
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / 15.0
        msg.range_min = self.rmin
        msg.range_max = self.rmax
        msg.ranges = out.tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
