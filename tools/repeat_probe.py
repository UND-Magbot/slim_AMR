#!/usr/bin/env python3
"""반복정밀도 실측 — 라이다 스캔끼리 맞춰서 '실제로' 처음 자리에서 얼마나 비켜 섰는지 잰다.

    python3 tools/repeat_probe.py              3600초 기록 (왕복을 돌려 둘 것)
    python3 tools/repeat_probe.py -t 1800
    python3 tools/repeat_probe.py --report logs/repeat_1014_1250.csv   기록만 다시 요약

듣기만 한다(로봇을 움직이지 않는다).

왜 따로 재나 (2026-10-14)
  api_node 의 '도착 위치 오차' 는 SLAM 이 낸 위치 기준이다. 10/08 에 api_node 를
  다시 띄울 때마다 위치가 약 10cm 옮겨졌는데(라이다-지도 일치율 23~31% -> 57~59%),
  그동안 도착 오차는 3.8mm 로 찍혔다. 위치 추정이 틀어지면 그 숫자에는 안 보인다.

방법
  왕복이 지점에서 기다리는 동안(/route/status state=waiting) 스캔 5장을 찍는다.
  지점마다 처음 선 스캔을 기준으로, 이후 스캔을 ICP(점-점, 2D)로 맞춰 '기준 자세에서
  본 지금 로봇 자리' 를 구한다. 지도도 SLAM 도 안 쓰므로 위치 추정이 틀어져도 상관없다.
  같은 순간 SLAM 이 낸 위치 차이도 같이 적어, 둘의 차이(= 위치 추정 틀어짐)를 본다.

기록 열 (기준 자세 기준, 앞 +, 왼쪽 +)
  real_fwd/real_left/real_yaw  : 라이다로 잰 실제 차이 [mm, mm, 도]
  slam_fwd/slam_left/slam_yaw  : SLAM 이 낸 위치 차이
  fit_mm, inlier               : ICP 잔차 중앙값, 맞은 점 비율 (나쁘면 사람·물체가 섞인 것)
"""
import argparse
import csv
import json
import math
import os
import statistics as st
import sys
import threading
import time
import urllib.request

import numpy as np

sys.path.insert(0, os.path.expanduser("~/ros2_ws/src/und_amr_bringup"))
from und_amr_bringup import scan_icp   # noqa: E402  api_node 와 같은 점-선 ICP (2026-10-14)

API = "http://localhost:8090"
N_SCANS = 5
RANGE_MAX = 8.0
LASER_XY_YAW = None          # base_footprint <- laser (TF 에서 한 번 읽는다)


# ------------------------------------------------------------------ ICP
def kabsch(a, b):
    """b ≈ R a + t 가 되는 R, t (2D)."""
    ca, cb = a.mean(0), b.mean(0)
    H = (a - ca).T @ (b - cb)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


def icp(src, dst, iters=50):
    """src(지금 로봇 기준 점) 를 dst(기준 자세 기준 점) 에 맞춘다.
    반환: 기준 자세에서 본 지금 로봇 자리 (x, y, yaw), 잔차 중앙값[m], 맞은 비율."""
    R, t = np.eye(2), np.zeros(2)
    thr = 0.20
    for k in range(iters):
        s = src @ R.T + t
        d2 = ((s[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        dist = np.sqrt(d2[np.arange(len(s)), j])
        m = dist < thr
        if m.sum() < 30:
            break
        dR, dt = kabsch(s[m], dst[j[m]])
        R, t = dR @ R, dR @ t + dt
        thr = max(0.03, min(thr, 3.0 * float(np.median(dist[m]))))
        if abs(math.atan2(dR[1, 0], dR[0, 0])) < 1e-5 and np.hypot(*dt) < 1e-5:
            break
    s = src @ R.T + t
    d2 = ((s[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
    dist = np.sqrt(d2.min(1))
    return (float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0]),
            float(np.median(dist)), float(np.mean(dist < 0.03)))


def scan_points(m):
    r = np.asarray(m.ranges, dtype=float)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.12) & (r < RANGE_MAX)
    r, a = r[ok], a[ok]
    lx, ly, lyaw = LASER_XY_YAW
    return np.stack([lx + r * np.cos(a + lyaw), ly + r * np.sin(a + lyaw)], 1)


# ------------------------------------------------------------------ 기록
def rel(p0, p1):
    """p0 자세에서 본 p1 (앞, 왼쪽, 방향)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    c, s = math.cos(p0[2]), math.sin(p0[2])
    d = p1[2] - p0[2]
    return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(d), math.cos(d))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def http_json(path):
    with urllib.request.urlopen(API + path, timeout=1.0) as f:
        return json.loads(f.read())


def record(sec, path):
    global LASER_XY_YAW
    import rclpy
    import tf2_ros
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration

    rclpy.init()
    node = Node("repeat_probe")
    # 회전 전 자세를 10초쯤 지나 묻는다 — 기본 10초 캐시로는 모자란다
    buf = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
    tf2_ros.TransformListener(buf, node)
    scans = []
    odoms = []                        # (헤더 시각, v, w) — 회전 전 정지 구간 찾기용
    lock = threading.Lock()

    def on_scan(m):
        with lock:
            scans.append((time.time(), m))
            del scans[:-450]          # 15Hz 30초
    node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)

    def on_odom(m):
        with lock:
            odoms.append((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z))
            del odoms[:-1200]         # 20Hz 60초
    node.create_subscription(Odometry, "/odom", on_odom, 50)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    def tf2d(a, b, at=None):
        t = rclpy.time.Time() if at is None else rclpy.time.Time(nanoseconds=int(at * 1e9))
        tr = buf.lookup_transform(a, b, t)
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    t0 = time.time()
    while LASER_XY_YAW is None and time.time() - t0 < 15:
        try:
            with lock:
                fid = scans[-1][1].header.frame_id if scans else None
            if fid:
                LASER_XY_YAW = tf2d("base_footprint", fid)
        except Exception:                                    # noqa: BLE001
            pass
        time.sleep(0.2)
    if LASER_XY_YAW is None:
        sys.exit("라이다 TF(base_footprint <- laser)를 못 읽었다")

    ref = {}                                  # 지점 -> (점들 목록, slam 자세)
    pre_ref = {}                              # 지점 -> 회전 전 (점들, slam, 법선)

    def pre_turn():
        """방금 끝난 큰 제자리 회전(150도 넘게) 바로 앞 정지 구간의 스캔과 그때 SLAM 자세.

        2026-11-25 남은 흩어짐이 진입이 끝난 자리에서 오는지, 180도 도는 동안 밀려서
        생기는지 가르려고 잰다. 시각은 모두 메시지 헤더 기준(받은 시각은 줄 서기로
        밀린다 — 측정 도구 조심)."""
        with lock:
            od = list(odoms)
            sc = list(scans)
        # ⚠ /odom 은 계단 값이다(v 약 0.0013 m/s, w 약 0.0145 rad/s 단위). 180도 회전은 지령이
        #   끊긴 뒤에도 7도쯤 더 돌고 출렁이며 그 사이 w 가 0 을 지난다 — 끝에서부터 각을
        #   쌓아 150도를 넘는 곳을 찾고, 거기서 w 가 한 계단 아래로 떨어질 때까지 앞으로 간다.
        i = len(od) - 1
        while i >= 0 and abs(od[i][2]) < 0.05:
            i -= 1
        if i < 1:
            return None, "회전 못 찾음"
        acc, m_ = 0.0, i
        while m_ > 0 and abs(acc) < math.radians(150):
            if abs(od[m_][1]) > 0.03 or od[i][0] - od[m_][0] > 15.0:
                return None, "큰 회전 아님 (%.0f도)" % math.degrees(acc)
            acc += od[m_ - 1][2] * (od[m_][0] - od[m_ - 1][0])
            m_ -= 1
        if abs(acc) < math.radians(150):
            return None, "큰 회전 아님 (%.0f도)" % math.degrees(acc)
        j = m_
        while j > 0 and abs(od[j - 1][2]) > 0.03:
            j -= 1
        ang = sum(od[k][2] * (od[k + 1][0] - od[k][0]) for k in range(j, i))
        if od[-1][0] - od[i][0] > 15.0:
            return None, "회전이 너무 예전"
        t_rot0 = od[j][0]
        # 정지 구간. POI 1 은 진입이 끝나자마자(아직 1cm/s 안팎) 돌기 시작해 완전 정지가 없다 —
        #   그때는 '거의 정지'(1.5cm/s 미만)를 받는다. 스캔 한 장(66ms) 동안 1mm 안쪽이다.
        for vmax, wmax in ((0.006, 0.016), (0.015, 0.03)):
            k = j - 1
            while k >= 0 and abs(od[k][1]) < vmax and abs(od[k][2]) < wmax:
                k -= 1
            if j - (k + 1) >= 2:
                break
        else:
            return None, "회전 전 정지 구간 없음"
        t_still0 = od[k + 1][0]
        got = [m for (_, m) in sc if t_still0 + 0.03 < stamp(m) < t_rot0 - 0.03]
        if len(got) < 2:
            return None, "회전 전 정지 %.2f초 — 스캔 %d장" % (t_rot0 - t_still0, len(got))
        got = got[-N_SCANS:]
        try:
            slam = tf2d("map", "base_footprint", stamp(got[len(got) // 2]))
        except Exception as e:                               # noqa: BLE001
            return None, "회전 전 TF 못 읽음 (%s)" % type(e).__name__
        return ([scan_points(m) for m in got], slam, math.degrees(ang), t_rot0 - t_still0), None

    def icp_med(pts, refp, guess):
        res = [scan_icp.icp(p[::4], refp[0][0], guess, dst_n=refp[2]) for p in pts]
        return (st.median(v[0][0] for v in res), st.median(v[0][1] for v in res),
                st.median(v[0][2] for v in res), st.median(v[2] for v in res))

    f = open(path, "w", newline="")
    w = csv.writer(f)
    w.writerow(["t", "target", "n", "real_fwd", "real_left", "real_yaw",
                "slam_fwd", "slam_left", "slam_yaw", "fit_mm", "inlier", "poi",
                "pre_fwd", "pre_left", "pre_slam_fwd", "pre_slam_left", "pre_inl",
                "rot_fwd", "rot_left", "rot_deg", "pre_still_s"])
    print("기록: %s (%.0f초)" % (path, sec), flush=True)
    seen = None
    prev_state = "waiting"          # 켜자마자 이미 기다리는 중이면 건너뛴다 (끝물일 수 있다)
    end = time.time() + sec
    while time.time() < end:
        try:
            r = http_json("/route/status")
        except Exception:                                    # noqa: BLE001
            time.sleep(0.5)
            continue
        key = (r.get("lap"), r.get("target"), r.get("state"))
        # ⚠ '이동 중 -> 대기' 로 바뀌는 순간에만 찍는다. 대기가 끝나 다음 목표로
        #   돌기 시작한 뒤에도 0.5초쯤 상태가 'waiting' 으로 남아, 그때 찍은 기준
        #   스캔이 7도 돌아가 있었다(2026-10-14, A +7.1도 두 번 똑같이).
        was, prev_state = prev_state, r.get("state")
        if r.get("state") != "waiting" or was == "waiting" or key == seen:
            time.sleep(0.1)
            continue
        seen = key
        tgt = r.get("target")
        # 지금 서 있는 POI 이름. 다음 목표가 B 면 A 지점에 서 있다.
        poi = r.get("a") if tgt == "B" else r.get("b")
        time.sleep(0.3)                       # 멈춘 직후 떨림이 가라앉게
        # 2026-11-25 움직임 판정을 map 대신 odom 으로 하고, 대기 안에서 다시 찍는다.
        #   map 기준으로 보면 180도 돈 직후 SLAM 이 보정을 내는 동안 '움직임' 으로 잡혀
        #   POI 2 도착 10회 중 5회를 버렸다(로봇은 서 있었다). odom 은 바퀴·IMU 라
        #   실제로 굴렀을 때만 바뀐다. 대기 4초 중 앞 3초 안에서 조용한 구간을 찾는다.
        got, slam, why = [], None, "스캔 부족"
        t_end = time.time() + 3.0
        while time.time() < t_end:
            try:
                o0 = tf2d("odom", "base_footprint")
            except Exception:                                # noqa: BLE001
                why = "odom 없음"
                time.sleep(0.1)
                continue
            t_a = time.time()
            while time.time() - t_a < 1.5:
                with lock:
                    got = [m for (ts, m) in scans if ts > t_a]
                if len(got) >= N_SCANS:
                    break
                time.sleep(0.05)
            try:
                o1 = tf2d("odom", "base_footprint")
                slam = tf2d("map", "base_footprint")
            except Exception:                                # noqa: BLE001
                why, slam = "TF 못 읽음", None
                continue
            if (math.hypot(o1[0] - o0[0], o1[1] - o0[1]) > 0.001
                    or abs(math.atan2(math.sin(o1[2] - o0[2]), math.cos(o1[2] - o0[2])))
                    > math.radians(0.1)):
                why, got = "찍는 동안 바퀴가 움직임", []
                continue
            if len(got) >= N_SCANS:
                break
        if len(got) < N_SCANS:
            print("  %s(%s): %s — 버림" % (tgt, poi, why), flush=True)
            continue
        pts = [scan_points(m) for m in got[:N_SCANS]]
        if len(pts) < 2 or slam is None:
            print("  %s: 스캔/위치 부족 — 건너뜀" % tgt, flush=True)
            continue
        # --- 회전 전 자리 (2026-11-25) ---
        pre, pwhy = pre_turn()
        pcols = [""] * 9
        if pre is None:
            print("  %s(%s): 회전 전 못 잼 — %s" % (tgt, poi, pwhy), flush=True)
        else:
            ppts, pslam, pdeg, pstill = pre
            if poi not in pre_ref:
                pre_ref[poi] = (ppts, pslam, scan_icp.normals(ppts[0]))
            pr = pre_ref[poi]
            a = icp_med(ppts, pr, rel(pr[1], pslam))        # 회전 전 자리 (회전 전 기준에서)
            b = icp_med(pts, pr, rel(pr[1], slam))          # 회전 뒤 자리 (같은 기준에서)
            psf, psl, _ = rel(pr[1], pslam)
            rf, rl = b[0] - a[0], b[1] - a[1]
            pcols = ["%.1f" % (a[0] * 1000), "%.1f" % (a[1] * 1000), "%.1f" % (psf * 1000),
                     "%.1f" % (psl * 1000), "%.2f" % min(a[3], b[3]),
                     "%.1f" % (rf * 1000), "%.1f" % (rl * 1000), "%.0f" % pdeg, "%.2f" % pstill]
            print("  %s(%s): 회전 전 실제 앞 %+6.1f 좌 %+6.1f | 회전으로 밀림 앞 %+6.1f 좌 %+6.1f mm "
                  "(odom %.0f도, 정지 %.2f초, 맞음 %.0f%%)"
                  % (tgt, poi, a[0] * 1000, a[1] * 1000, rf * 1000, rl * 1000, pdeg, pstill,
                     min(a[3], b[3]) * 100), flush=True)
        if poi not in ref:                     # 2026-11-25 POI 이름으로 (경로가 바뀌어도 A·B 가 섞이지 않게)
            # 기준은 점을 다 쓴다 (점-선 ICP 의 법선도 한 번만 구한다)
            ref[poi] = (pts, slam, scan_icp.normals(pts[0]))
            print("  %s(%s): 기준 스캔 저장 (SLAM %.3f, %.3f, %.1f도)"
                  % (tgt, poi, slam[0], slam[1], math.degrees(slam[2])), flush=True)
            continue
        rpts, rslam, rn = ref[poi]
        dst = rpts[0]
        guess = rel(rslam, slam)
        res = [scan_icp.icp(p[::4], dst, guess, dst_n=rn) for p in pts]
        x = st.median(v[0][0] for v in res)
        y = st.median(v[0][1] for v in res)
        yaw = st.median(v[0][2] for v in res)
        fit = st.median(v[1] for v in res)
        inl = st.median(v[2] for v in res)
        sf, sl, sy = rel(rslam, slam)
        w.writerow(["%.2f" % time.time(), tgt, len(res), "%.1f" % (x * 1000), "%.1f" % (y * 1000),
                    "%.2f" % math.degrees(yaw), "%.1f" % (sf * 1000), "%.1f" % (sl * 1000),
                    "%.2f" % math.degrees(sy), "%.1f" % (fit * 1000), "%.2f" % inl, poi] + pcols)
        f.flush()
        print("  %s(%s): 실제 앞 %+6.1f 좌 %+6.1f mm %+5.2f도 | SLAM 앞 %+6.1f 좌 %+6.1f mm | 맞음 %.0f%% 잔차 %.0fmm"
              % (tgt, poi, x * 1000, y * 1000, math.degrees(yaw), sf * 1000, sl * 1000,
                 inl * 100, fit * 1000), flush=True)
    f.close()
    ex.shutdown()
    rclpy.shutdown()


def report(path):
    R = list(csv.DictReader(open(path)))
    if not R:
        print("기록 없음")
        return
    # 2026-11-25 POI 이름이 있으면 그것으로 묶는다 (A·B 는 경로마다 다른 POI 다)
    key = lambda r: r.get("poi") or r["target"]       # noqa: E731
    for tgt in sorted(set(key(r) for r in R)):
        xs = [r for r in R if key(r) == tgt and float(r["inlier"]) >= 0.5]
        if not xs:
            continue
        def col(k):
            return [float(r[k]) for r in xs]
        rf, rl, ry = col("real_fwd"), col("real_left"), col("real_yaw")
        sf, sl = col("slam_fwd"), col("slam_left")
        dist = [math.hypot(a, b) for a, b in zip(rf, rl)]
        print("== 지점 %s  %d회 (맞음 50%% 미만 %d회 뺌)"
              % (tgt, len(xs), sum(1 for r in R if key(r) == tgt) - len(xs)))
        print("  실제(라이다)  앞 %+5.1f ±%4.1f mm | 좌 %+5.1f ±%4.1f mm | 방향 %+.2f ±%.2f도 | 기준에서 거리 평균 %.1f 최대 %.1f mm"
              % (st.mean(rf), st.pstdev(rf), st.mean(rl), st.pstdev(rl), st.mean(ry), st.pstdev(ry),
                 st.mean(dist), max(dist)))
        print("  SLAM 생각    앞 %+5.1f ±%4.1f mm | 좌 %+5.1f ±%4.1f mm"
              % (st.mean(sf), st.pstdev(sf), st.mean(sl), st.pstdev(sl)))
        e = [math.hypot(a - c, b - d) for a, b, c, d in zip(rf, rl, sf, sl)]
        print("  실제와 SLAM 차이(위치 추정 틀어짐) 평균 %.1f 최대 %.1f mm" % (st.mean(e), max(e)))
        # 2026-11-25 회전 전 자리와 회전으로 밀린 양 (있을 때만)
        ps = [r for r in xs if r.get("pre_fwd") and float(r.get("pre_inl") or 0) >= 0.5]
        if len(ps) >= 2:
            def pc(k):
                return [float(r[k]) for r in ps]
            pf, pl, rf2, rl2 = pc("pre_fwd"), pc("pre_left"), pc("rot_fwd"), pc("rot_left")
            print("  회전 전 실제  앞 %+5.1f ±%4.1f mm | 좌 %+5.1f ±%4.1f mm  (%d회, 회전 전 기준)"
                  % (st.mean(pf), st.pstdev(pf), st.mean(pl), st.pstdev(pl), len(ps)))
            print("  회전으로 밀림 앞 %+5.1f ±%4.1f mm | 좌 %+5.1f ±%4.1f mm  (회전 뒤 - 회전 전, 진입 방향 기준)"
                  % (st.mean(rf2), st.pstdev(rf2), st.mean(rl2), st.pstdev(rl2)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-t", type=float, default=3600.0)
    ap.add_argument("--report")
    a = ap.parse_args()
    if a.report:
        report(a.report)
        return
    path = os.path.expanduser(time.strftime("~/projects/UND_AMR/logs/repeat_%m%d_%H%M.csv"))
    try:
        record(a.t, path)
    finally:
        if os.path.exists(path):
            report(path)


if __name__ == "__main__":
    main()
