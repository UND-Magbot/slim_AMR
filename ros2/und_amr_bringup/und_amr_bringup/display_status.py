"""로봇 화면 안내용 상태 (2026-12-04) — api_node 믹스인 + 순수 판단 함수.

사용자: "화면에 이제 ui만들자 해당 이동 안내용 sw인데 이동중, 충전중, 대기중, A목적지 이동중
렉 진입중 렉 올리는중 내리는중 안내용으로 만들어야해".

GET /display        로봇 모니터(1024x600)에 띄우는 전체 화면 안내 (display_ui.py)
GET /display/status 이 파일의 display_status() — 0.5초마다 화면이 묻는다

display_state(s) 는 ROS 없이 시험할 수 있게 상태 묶음(dict)만 받는다. 위에서부터 먼저 맞는 것을 고른다.
"""
import time

# mode -> 화면 색 · 그림 (display_ui.py 가 같은 이름을 쓴다)
MODES = ("estop", "error", "lift_up", "lift_down", "to_rack", "rack_enter", "rack_exit",
         "rack_out", "to_charger", "docking", "charger_out", "moving", "waiting",
         "charging", "idle")

JOB_TO_RACK = ("moving", "looking")
JOB_ENTER = ("staging", "entering", "preflip")
JOB_EXIT = ("exiting", "exit_fix")
CD_MOVE = ("moving", "aligning")
CD_DOCK = ("maneuver", "backing")
TASK_NAME_S = 600.0          # 지점 이동 이름(hw_task_note)을 이만큼 믿는다


def place_name(name):
    """POI 이름을 화면용으로: '3' -> '3번 지점', 나머지는 그대로."""
    if name is None:
        return None
    s = str(name).strip()
    return ("%s번 지점" % s) if s.isdigit() else s


def josa_ro(word):
    """'(으)로' — 받침(ㄹ 제외) 있으면 '으로'. 숫자 · 영문 끝도 읽는 소리로 본다."""
    if not word:
        return "로"
    c = word[-1]
    if "가" <= c <= "힣":
        jong = (ord(c) - 0xAC00) % 28
        return "으로" if jong not in (0, 8) else "로"      # 8 = ㄹ
    if c.isdigit():
        return "으로" if c in "036" else "로"               # 영 · 삼 · 육 (일 · 칠 · 팔 은 ㄹ)
    return "로"


def toward(name):
    """'3번 지점으로', '충전소1로'."""
    p = place_name(name)
    return "%s%s" % (p, josa_ro(p)) if p else None


def display_state(s):
    """s: estop, lift, lift_alarm, job, route, cdock, cleave, rco, nav_state, blocked,
    task_name, battery {soc, state}. -> {mode, title, dest, sub, carrying, battery, charging}."""
    lift = s.get("lift")
    job = s.get("job") or {}
    route = s.get("route") or {}
    cd = s.get("cdock") or {}
    bat = s.get("battery") or {}
    carrying = lift in ("top", "stopped")
    charging = bat.get("state") == "charging"
    out = {"carrying": carrying, "battery": bat.get("soc"), "charging": charging,
           "dest": None, "sub": "", "blocked": bool(s.get("blocked"))}

    def done(mode, title, dest=None, sub=""):
        out.update(mode=mode, title=title, dest=dest, sub=sub)
        if out["blocked"] and mode in ("moving", "to_rack", "to_charger"):
            out["sub"] = "앞에 장애물이 있어 잠시 멈췄습니다"
        return out

    if s.get("estop"):
        return done("estop", "비상정지", sub="비상정지 버튼이 눌려 있습니다")
    if s.get("lift_alarm"):
        return done("error", "리프트 확인 필요", sub="리프트 센서가 맞지 않습니다")
    if lift == "up":
        return done("lift_up", "렉 올리는 중", sub="잠시 기다려 주세요")
    if lift == "down":
        return done("lift_down", "렉 내리는 중", sub="잠시 기다려 주세요")
    rl = route.get("lift") if route.get("state") == "lifting" else None
    if rl:                                       # 명령을 보냈는데 아직 움직임을 못 봄
        return (done("lift_up", "렉 올리는 중", sub="잠시 기다려 주세요") if rl.get("cmd") == "up"
                else done("lift_down", "렉 내리는 중", sub="잠시 기다려 주세요"))
    js = job.get("state")
    if js in JOB_TO_RACK:
        return done("to_rack", "렉으로 이동 중", toward(job.get("poi")))
    if js in JOB_ENTER:
        return done("rack_enter", "렉 진입 중", place_name(job.get("poi")), "렉 밑으로 천천히 들어갑니다")
    if js in JOB_EXIT:
        return done("rack_exit", "렉에서 나오는 중", place_name(job.get("poi")), "천천히 빠져나옵니다")
    if (s.get("rco") or {}).get("state") == "leaving":
        return done("rack_out", "렉을 싣고 나오는 중", sub="천천히 빠져나온 뒤 출발합니다")
    cs = cd.get("state")
    if cs in CD_MOVE:
        return done("to_charger", "충전소로 이동 중", toward(cd.get("poi")))
    if cs in CD_DOCK:
        return done("docking", "충전소 도킹 중", place_name(cd.get("poi")), "뒤로 천천히 붙습니다")
    if (s.get("cleave") or {}).get("state") == "leaving":
        return done("charger_out", "충전소에서 나오는 중", sub="앞으로 천천히 나갑니다")
    rs = route.get("state")
    if rs in ("going", "waiting", "retry", "docking"):
        tgt = route.get("a") if route.get("target") == "A" else route.get("b")
        if rs == "going":
            return done("moving", "이동 중", toward(tgt))
        if rs == "retry":
            return done("waiting", "잠시 대기", sub="다시 출발을 준비하고 있습니다")
        if rs == "waiting":
            return done("waiting", "잠시 대기", sub="곧 %s 출발합니다" % (toward(tgt) or "다음 목적지로"))
    if s.get("nav_state") in ("sending", "active"):
        return done("moving", "이동 중", toward(s.get("task_name")))
    if charging:
        soc = bat.get("soc")
        return done("charging", "충전 중", sub=("배터리 %d%%" % soc) if soc is not None else "")
    return done("idle", "대기 중", sub="")


class DisplayMixin:
    def display_status(self):
        with self.lock:
            lift = self.lift if time.time() - getattr(self, "lift_t", 0.0) < 5.0 else None
            estop = self.estop
        task = getattr(self, "_hw_task", None) or {}
        task_name = (task.get("name") if task.get("kind") == "poi"
                     and time.time() - task.get("t", 0.0) < TASK_NAME_S else None)
        sw = getattr(self, "_stopw", None) or {}
        try:
            bat = self.battery_state()
        except Exception:                                    # noqa: BLE001
            bat = {}
        st = display_state({
            "estop": estop, "lift": lift, "lift_alarm": getattr(self, "lift_alarm", None),
            "job": getattr(self, "job", {}), "route": getattr(self, "route", {}),
            "cdock": getattr(self, "cdock", {}), "cleave": getattr(self, "cleave", {}),
            "rco": getattr(self, "rco", {}), "nav_state": getattr(self, "nav_state", None),
            "blocked": bool(sw.get("alerted")), "task_name": task_name,
            "battery": {"soc": bat.get("soc"), "state": bat.get("state")},
        })
        st["t"] = time.time()
        return st
