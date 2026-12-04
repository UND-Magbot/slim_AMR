"""STM 보드 외부 입력에 따른 동작 — api_node 믹스인 (2026-12-04).

입력 (펌웨어 io_in.c → base_node /io_state → api_node._on_io):
  PB3  ESTOP      평소 0, 누르면 1 (평소 GND 로 닫힘 → 선이 끊겨도 1)
  PD3  소리 버튼  평소 0, 누르면 1   (12/04 사용자 정정: 처음엔 PD3 전원 · PA15 소리라고 했음)
  PA15 전원 버튼  평소 0, 누르면 1
  PC0 PE1 PB7 PB4 근접센서 4개 (리프트 링) — PNP, 펌웨어 풀다운. 링이 가까우면 1 = 리프트 내려감,
                  멀면 0 = 올라감 (12/04 시험: 올림 시작 0.3~0.4초 안에 4개가 함께 0).
  사용자 12/04: "4개가 전부다 정상작동하는지 확인을 위해 필요한거". 4개가 같지 않으면 센서 이상 또는
  리프트 기울어짐으로 알리고, 올림 · 내림이 끝났는데 센서가 기대와 다르면 경고한다. 리프트를 멈추거나
  막지는 않는다(알리기만).
  사용자 12/04: "랙올리고 내릴때 한개라도 안올라가고 안내려가면 오류팝업띄워줘야해" → 그 경고를
  lift_alarm 으로 남겨 웹이 팝업으로 띄운다(/chassis/status). 확인을 누르면(POST /lift/alarm/ack) 닫힌다.

ESTOP (사용자 12/04: "풀었다가 해제되면 다시 움직이는게 나을거같아"):
  - 바퀴 · 리프트를 실제로 세우는 것은 펌웨어다(PC 를 거치지 않음). 여기서는 PC 쪽 일을 맞춘다.
  - 눌림: 하던 일을 기억해 두고(_hw_resume_plan), 웹 비상정지와 같은 처리(estop=True,
    stop_now, 리프트 정지)를 한다.
  - 풀림: 웹에서 건 비상정지가 없으면 estop 을 풀고, ESTOP_RESUME_DELAY_S 뒤 기억한 일을
    이어서 한다 — 왕복(그 구간부터) · 충전소 도킹 · 지점 이동 · 지도 위 이동.
    렉 작업과 리프트 동작 중이던 왕복은 반쯤 한 상태를 알 수 없어 이어 하지 않고 알린다.
  - 웹 비상정지(estop_sw)와 버튼(estop_hw)은 따로 둔다: 버튼을 풀어도 웹에서 건 것은 남는다.

전원 버튼 (사용자 12/04: "전원버튼으로 STM보드 제외 나머지를 껏다켰다"):
  - 릴레이가 없어 STM 은 전원을 못 끊는다. 켜기: 누르면 펌웨어(eth_wol.c)가 랜으로 매직 패킷을
    보낸다(12/04 노트북으로 WoL 켜짐 확인). 끄기: 여기서 POWER_HOLD_S 이상 누르고 있으면
    로봇을 세우고 PC 를 안전 종료한다(systemctl poweroff). 짧게 누르면 PC 쪽은 아무 일 없음.
  - 서비스 계정이 끄려면 polkit 허용이 필요하다: deploy/polkit/50-und-amr-poweroff.pkla (sudo 설치).
  - PC 만 꺼진다 — STM · 모터 드라이브 · 라이다는 배터리에 붙은 채 켜져 있다(바퀴는 정지 유지).

소리 버튼 (사용자 12/04: "사운드버튼은 소리 ON/OFF"):
  - 누를 때마다 AUX(Master) 음소거를 켜고 끈다. 상태는 파일에 남겨 다시 켜도 그대로.
"""
import copy
import os
import subprocess
import time


class HwInputsMixin:
    ESTOP_RESUME_DELAY_S = 1.0          # 펌웨어가 지령을 다시 받고 드라이브가 설 시간
    ESTOP_ENABLE_WAIT_S = 5.0           # 풀린 뒤 드라이브가 다시 켜지기를 기다리는 한도 (축 해제했으므로)
    PROX_PINS = ("PC0", "PE1", "PB7", "PB4")
    PROX_NAMES = ("근접1", "근접2", "근접3", "근접4")
    LIFT_MIXED_S = 1.0                  # 4개가 이만큼 계속 다르면 경고 (움직이는 중 잠깐은 괜찮다)
    LIFT_CHECK_DELAY_S = 0.5            # 올림/내림이 끝나고 이만큼 뒤 센서 확인
    PIN_SOUND = "PD3"
    PIN_POWER = "PA15"
    POWER_HOLD_S = 2.0                  # 전원 버튼을 이만큼 누르고 있으면 PC 종료 (짧게 = 실수 방지)
    SND_MUTE_FILE = os.path.expanduser("~/.und_amr_sound_muted")

    # ------------------------------------------------------------ 공통
    def hw_task_note(self, kind, **kw):
        """사용자가 HTTP 로 시킨 이동을 기억한다 (ESTOP 이 풀리면 다시 시키려고)."""
        self._hw_task = dict(kind=kind, t=time.time(), **kw)

    # ------------------------------------------------------------ 리프트 근접센서
    def lift_sensor(self, lv=None):
        """근접센서 4개 -> {'state': 'down'|'up'|'mixed'|None, 'near': [..], 'odd': [이름..]}."""
        if lv is None:
            lv = {q["pin"]: q["level"] for q in (getattr(self, "io", None) or {}).get("pins", [])}
        vals = [lv.get(p) for p in self.PROX_PINS]
        if any(v is None for v in vals):
            return {"state": None, "near": vals, "odd": []}
        if all(vals):
            st, odd = "down", []
        elif not any(vals):
            st, odd = "up", []
        else:
            st = "mixed"
            # 소수 쪽 센서를 '다른 센서' 로 본다. 2:2 이면 링 가까움(1) 쪽을 적는다.
            ones = sum(vals)
            minority = 0 if ones * 2 > len(vals) else 1
            odd = [n for n, v in zip(self.PROX_NAMES, vals) if v == minority]
        return {"state": st, "near": vals, "odd": odd}

    def _hw_lift_watch(self, cur):
        ls = self.lift_sensor(cur)
        now = time.time()
        if ls["state"] == "mixed":
            t0 = getattr(self, "_hw_mixed_t", None)
            if t0 is None:
                self._hw_mixed_t = now
            elif now - t0 >= self.LIFT_MIXED_S and now - getattr(self, "_hw_mixed_warn_t", 0.0) > 60.0:
                self._hw_mixed_warn_t = now
                self.get_logger().warn("리프트 근접센서가 서로 다름 %s — 다른 쪽: %s (센서 이상 또는 리프트 기울어짐)"
                                       % (ls["near"], ", ".join(ls["odd"])))
        else:
            self._hw_mixed_t = None

    def lift_alarm_ack(self):
        self.lift_alarm = None
        return True, "확인했습니다"

    def hw_lift_done(self, state):
        """리프트 올림/내림이 끝남(top/bottom) -> 잠시 뒤 센서가 맞는지 본다."""
        if state not in ("top", "bottom"):
            return
        old = getattr(self, "_hw_lift_check_timer", None)
        if old is not None:
            self.destroy_timer(old)
        want = "up" if state == "top" else "down"

        def chk():
            tm = getattr(self, "_hw_lift_check_timer", None)
            if tm is not None:
                self.destroy_timer(tm)
                self._hw_lift_check_timer = None
            ls = self.lift_sensor()
            if ls["state"] is None:
                return
            if ls["state"] == want:
                self.get_logger().info("리프트 %s 확인: 근접센서 4개 모두 %s" % (
                    "올림" if want == "up" else "내림", "링 없음" if want == "up" else "링 가까움"))
                return
            bad = [n for n, v in zip(self.PROX_NAMES, ls["near"]) if v != (1 if want == "down" else 0)]
            msg = ("리프트 %s 끝났는데 %s 이(가) %s — 센서 또는 리프트를 확인하세요" % (
                "올림이" if want == "up" else "내림이", ", ".join(bad),
                "아직 링 가까움(안 올라감)" if want == "up" else "링이 없음(안 내려감)"))
            self.get_logger().warn(msg)
            self.lift_alarm = {"id": int(time.time() * 1000), "t": time.time(), "message": msg,
                               "sensors": ls["near"]}
        self._hw_lift_check_timer = self.create_timer(self.LIFT_CHECK_DELAY_S, chk)

    def _hw_io_edges(self, prev, cur):
        """/io_state 한 번마다 부른다. prev / cur: {핀: 0|1}."""
        self._hw_lift_watch(cur)
        if "PB3" in cur:
            if "PB3" not in prev:
                if cur["PB3"] == 1:
                    self._hw_estop_on(boot=True)      # 켤 때 이미 눌려 있음
            elif prev["PB3"] != cur["PB3"]:
                if cur["PB3"] == 1:
                    self._hw_estop_on()
                else:
                    self._hw_estop_off()
        s, p = self.PIN_SOUND, self.PIN_POWER
        if prev.get(s) == 0 and cur.get(s) == 1:
            self.sound_mute_toggle()
        if p in prev and prev[p] != cur.get(p):
            self._hw_power_edge(cur.get(p) == 1)

    # ------------------------------------------------------------ 전원 버튼 (길게 = PC 끄기)
    def _hw_power_edge(self, pressed):
        old = getattr(self, "_hw_power_timer", None)
        if old is not None:
            self.destroy_timer(old)
            self._hw_power_timer = None
        if pressed:
            self._hw_power_timer = self.create_timer(self.POWER_HOLD_S, self._hw_power_fire)

    def _hw_power_fire(self):
        tm = getattr(self, "_hw_power_timer", None)
        if tm is not None:
            self.destroy_timer(tm)
            self._hw_power_timer = None
        self.get_logger().warn("전원 버튼 %.0f초 눌림 — 로봇을 세우고 PC 를 끕니다" % self.POWER_HOLD_S)
        self.stop_now()
        self.lift_stop_async()
        try:
            r = subprocess.run(["systemctl", "poweroff"], capture_output=True, text=True, timeout=10)
            err = "" if r.returncode == 0 else (r.stderr or r.stdout).strip()[:160]
        except (OSError, subprocess.SubprocessError) as e:
            err = str(e)
        if err:
            self.get_logger().error("PC 를 끄지 못했습니다: %s (deploy/polkit 허용 설치 필요)" % err)
            return False
        return True

    # ------------------------------------------------------------ ESTOP
    def _hw_estop_on(self, boot=False):
        self.estop_hw = True
        plan = None if boot else self._hw_resume_plan()
        self._hw_resume = plan
        self.estop = True
        self.stop_now()
        self.lift_stop_async()
        self.get_logger().warn(
            "비상정지 버튼 눌림%s — 모두 멈춤. %s"
            % (" (켤 때부터)" if boot else "",
               "풀면 이어서 할 일: %s" % self._hw_plan_text(plan) if plan and plan.get("kind") != "none"
               else (plan or {}).get("why", "이어서 할 일 없음")))

    def _hw_estop_off(self):
        self.estop_hw = False
        self.estop = bool(getattr(self, "estop_sw", False))
        if self.estop:
            self.get_logger().warn("비상정지 버튼 풀림 — 웹에서 건 비상정지가 남아 있어 그대로 멈춰 있습니다")
            return
        plan = getattr(self, "_hw_resume", None)
        self.get_logger().info("비상정지 버튼 풀림 — 다시 움직일 수 있습니다%s"
                               % (", %.0f초 뒤 이어서: %s" % (self.ESTOP_RESUME_DELAY_S, self._hw_plan_text(plan))
                                  if plan and plan.get("kind") != "none" else ""))
        if plan and plan.get("kind") != "none":
            old = getattr(self, "_hw_resume_timer", None)
            if old is not None:
                self.destroy_timer(old)
            self._hw_resume_timer = self.create_timer(self.ESTOP_RESUME_DELAY_S, self._hw_resume_run)

    def _hw_moving(self):
        return (getattr(self, "nav_state", "") in ("sending", "active")
                or getattr(self, "nav_goal", None) is not None
                or getattr(self, "_np", None) is not None
                or getattr(self, "_turning", False)
                or getattr(self, "_depart_timer", None) is not None)

    def _hw_resume_plan(self):
        """지금 하는 일 -> 풀렸을 때 다시 할 일. 없으면 None, 못 이으면 kind 'none'."""
        r = getattr(self, "route", {}) or {}
        if r.get("state") in self.ROUTE_BUSY:
            if r.get("state") == "lifting":
                return {"kind": "none", "why": "리프트 동작 중이던 왕복은 이어 하지 않습니다 (리프트 확인 후 다시 시작)"}
            return {"kind": "route", "route": copy.deepcopy(r)}
        if (getattr(self, "job", {}) or {}).get("state") in self.JOB_BUSY:
            return {"kind": "none", "why": "렉 작업은 이어 하지 않습니다 (렉 확인 후 다시 시작)"}
        cd = getattr(self, "cdock", {}) or {}
        if cd.get("state") in tuple(self.CD_BUSY) + ("starting",) and cd.get("poi"):
            return {"kind": "dock", "name": cd["poi"]}
        if self._hw_moving():
            t = getattr(self, "_hw_task", None)
            if t and t.get("kind") in ("poi", "nav"):
                return dict(t)
            return {"kind": "none", "why": "무슨 이동이었는지 몰라 이어 하지 않습니다"}
        return None

    @staticmethod
    def _hw_plan_text(p):
        if not p:
            return "없음"
        k = p.get("kind")
        if k == "route":
            r = p["route"]
            return "왕복 %s <-> %s (%s 쪽으로)" % (r.get("a"), r.get("b"), r.get("target"))
        if k == "dock":
            return "충전소 도킹 (%s)" % p["name"]
        if k == "poi":
            return "지점 이동 (%s)" % p["name"]
        if k == "nav":
            return "지도 위 이동 (%.2f, %.2f)" % (p["x"], p["y"])
        return p.get("why", "-")

    def _hw_drives_ready(self):
        """두 축 모두 켜짐(enabled) — 펌웨어가 ESTOP 풀림 때 축을 다시 잡는다(12/04)."""
        with self.lock:
            ms = dict(getattr(self, "motors", {}) or {})
        return len(ms) >= 2 and all(str(m.get("enabled")) == "True" for m in ms.values())

    def _hw_resume_run(self):
        tm = getattr(self, "_hw_resume_timer", None)
        if tm is not None:
            self.destroy_timer(tm)
            self._hw_resume_timer = None
        p = getattr(self, "_hw_resume", None)
        if not p or p.get("kind") == "none":
            self._hw_resume = None
            return
        if not self._hw_drives_ready():
            t0 = getattr(self, "_hw_resume_wait_t0", None) or time.time()
            self._hw_resume_wait_t0 = t0
            if time.time() - t0 < self.ESTOP_ENABLE_WAIT_S and not self.estop:
                self._hw_resume_timer = self.create_timer(0.5, self._hw_resume_run)
                return
            self._hw_resume, self._hw_resume_wait_t0 = None, None
            self.get_logger().warn("비상정지 풀림 — 드라이브가 다시 켜지지 않아 이어서 하지 않습니다 (웹에서 모터 사용 확인)")
            return
        self._hw_resume, self._hw_resume_wait_t0 = None, None
        if self.estop or self.control_mode != "auto":
            self.get_logger().warn("이어서 하지 않음: %s" % ("비상정지 중" if self.estop else "수동 모드"))
            return
        k = p["kind"]
        if k == "route":
            rr = p["route"]
            if rr.get("state") in ("waiting", "retry"):
                rr["until"] = time.time()            # 기다리던 중이면 바로 다음으로
                self.route = rr
                ok, msg = True, "왕복 이어서"
            else:
                self.route = rr
                ok, msg = self._route_send()
                if not ok:
                    self.route.update(state="failed", message=msg)
        elif k == "dock":
            ok, msg = self.cdock_start(p["name"])
        elif k == "poi":
            ok, msg = self.poi_goto(p["name"])
        else:
            why = self._loc_unsure()
            ok, msg = (False, why) if why else self.nav_goto(p["x"], p["y"], p["yaw"])
        (self.get_logger().info if ok else self.get_logger().warn)(
            "비상정지 풀림 — 이어서 %s: %s" % ("함" if ok else "못 함", msg))

    # ------------------------------------------------------------ 소리 버튼
    def _snd_muted_saved(self):
        try:
            with open(self.SND_MUTE_FILE) as f:
                return f.read().strip() == "1"
        except OSError:
            return False

    def sound_apply_saved_mute(self):
        """기동 때 한 번: 소리 버튼으로 꺼 둔 상태면 다시 끈다."""
        if self._snd_muted_saved():
            try:
                self._snd_amixer("sset", "Master", "mute")
            except (OSError, subprocess.SubprocessError):
                pass

    def sound_mute_toggle(self):
        mute = not self._snd_muted_saved()
        # ⚠ 12/04: Master 만 켜면 소리가 안 났다 — Master 를 끄는 동안 데스크톱 오디오(PulseAudio)가
        #   AUX 스위치(Headphone)까지 꺼 두었다. 켤 때는 Headphone 도 같이 켠다(웹 볼륨 조절과 같게).
        rc, out = 0, ""
        try:
            cmds = ([("sset", "Master", "mute")] if mute
                    else [("sset", "Master", "unmute"), ("sset", "Headphone", "100%", "unmute")])
            for args in cmds:
                rc, out = self._snd_amixer(*args)
                if rc != 0:
                    break
        except (OSError, subprocess.SubprocessError) as e:
            rc, out = 1, str(e)
        if rc != 0:
            self.get_logger().warn("소리 버튼: 바꾸지 못함 — %s" % out.strip()[:120])
            return False
        try:
            with open(self.SND_MUTE_FILE, "w") as f:
                f.write("1" if mute else "0")
        except OSError:
            pass
        # 재생은 멈추지 않는다 — 소리만 줄였다가 다시 누르면 하던 소리가 이어서 들린다
        # (12/04 사용자: "sound on 되고 계속 소리가 나야하는데 그게 안되는거 같아서")
        self.get_logger().info("소리 버튼: 소리 %s" % ("끔" if mute else "켬"))
        return True
