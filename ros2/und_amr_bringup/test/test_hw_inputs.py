"""ESTOP 버튼 · 소리 버튼 동작 (hw_inputs.py, 2026-12-04).

사용자: ESTOP 은 "풀었다가 해제되면 다시 움직이는게 나을거같아", 소리 버튼은 "소리 ON/OFF".
"""
import types

from und_amr_bringup.hw_inputs import HwInputsMixin


class _Fake(HwInputsMixin):
    ROUTE_BUSY = ("going", "waiting", "retry", "lifting", "docking")
    JOB_BUSY = ("moving", "entering")
    CD_BUSY = ("moving", "aligning", "maneuver", "backing")

    def __init__(self, tmp):
        self.SND_MUTE_FILE = str(tmp / "muted")
        self.estop = False
        self.estop_sw = False
        self.estop_hw = False
        self.control_mode = "auto"
        self.route = {"state": "idle"}
        self.job = {"state": "idle"}
        self.cdock = {"state": "idle"}
        self.nav_state = "idle"
        self.calls, self.logs, self.timers, self.amixer = [], [], [], []
        import threading
        self.lock = threading.Lock()
        self.motors = {"axis1": {"enabled": "True"}, "axis2": {"enabled": "True"}}
        lg = lambda s: self.logs.append(s)                       # noqa: E731
        self.get_logger = lambda: types.SimpleNamespace(info=lg, warn=lg, error=lg)

    def stop_now(self):
        self.calls.append("stop_now")
        if self.route.get("state") in self.ROUTE_BUSY:          # 진짜 stop_now 처럼 왕복을 끊는다
            self.route["state"] = "canceled"

    def lift_stop_async(self):
        self.calls.append("lift_stop")

    def create_timer(self, dt, cb):
        self.timers.append(cb)
        return cb

    def destroy_timer(self, t):
        pass

    def _route_send(self):
        self.calls.append(("route_send", self.route["target"], self.route["state"]))
        return True, "ok"

    def poi_goto(self, name):
        self.calls.append(("poi_goto", name))
        return True, "ok"

    def cdock_start(self, name):
        self.calls.append(("cdock", name))
        return True, "ok"

    def _loc_unsure(self):
        return None

    def nav_goto(self, x, y, yaw):
        self.calls.append(("nav", x, y, yaw))
        return True, "ok"

    def _snd_amixer(self, *a):
        self.amixer.append(a)
        return 0, ""

    def sound_stop(self):
        self.calls.append("sound_stop")


def _press(n, v):
    n._hw_io_edges({"PB3": 1 - v, "PD3": 0}, {"PB3": v, "PD3": 0})


def test_estop_pauses_route_and_resumes_same_leg(tmp_path):
    n = _Fake(tmp_path)
    n.route = {"state": "going", "a": "1", "b": "2", "target": "B", "lap": 2}
    _press(n, 1)
    assert n.estop and n.estop_hw and "stop_now" in n.calls and "lift_stop" in n.calls
    assert n.route["state"] == "canceled"
    _press(n, 0)
    assert not n.estop and len(n.timers) == 1          # 1초 뒤 이어서
    n.timers[0]()
    assert n.calls[-1] == ("route_send", "B", "going") and n.route["lap"] == 2


def test_estop_release_keeps_web_estop(tmp_path):
    n = _Fake(tmp_path)
    n.route = {"state": "going", "a": "1", "b": "2", "target": "A"}
    _press(n, 1)
    n.estop_sw = True                                   # 그사이 웹에서도 비상정지
    _press(n, 0)
    assert n.estop and n.timers == []


def test_estop_resumes_poi_goto_and_not_rack_job(tmp_path):
    n = _Fake(tmp_path)
    n.hw_task_note("poi", name="2")
    n.nav_state = "active"
    _press(n, 1)
    _press(n, 0)
    n.timers[0]()
    assert n.calls[-1] == ("poi_goto", "2")
    m = _Fake(tmp_path)
    m.job = {"state": "entering"}
    _press(m, 1)
    _press(m, 0)
    assert m.timers == [] and any("렉 작업" in s for s in m.logs)


def test_estop_held_at_boot_stops_without_plan(tmp_path):
    n = _Fake(tmp_path)
    n._hw_io_edges({}, {"PB3": 1})
    assert n.estop and n._hw_resume is None


def test_sound_button_toggles_and_remembers(tmp_path):
    n = _Fake(tmp_path)
    n._hw_io_edges({"PD3": 0}, {"PD3": 1})
    assert n.amixer[-1] == ("sset", "Master", "mute") and n._snd_muted_saved()
    n._hw_io_edges({"PD3": 1}, {"PD3": 0})           # 손 뗄 때는 아무 일 없음
    assert len(n.amixer) == 1
    n._hw_io_edges({"PD3": 0}, {"PD3": 1})
    assert ("sset", "Master", "unmute") in n.amixer and n.amixer[-1] == ("sset", "Headphone", "100%", "unmute")
    assert not n._snd_muted_saved()
    assert "sound_stop" not in n.calls                 # 끌 때도 재생은 계속 (켜면 이어서 들림)


def test_power_button_long_press_powers_off_short_does_not(tmp_path, monkeypatch):
    import subprocess
    ran = []
    monkeypatch.setattr(subprocess, "run",
                        lambda cmd, **k: ran.append(cmd) or types.SimpleNamespace(returncode=0, stdout="", stderr=""))
    n = _Fake(tmp_path)
    n._hw_io_edges({"PA15": 0}, {"PA15": 1})            # 누름 → 2초 타이머
    assert len(n.timers) == 1
    n._hw_io_edges({"PA15": 1}, {"PA15": 0})            # 짧게 뗌 → 취소
    assert n._hw_power_timer is None and ran == []
    n._hw_io_edges({"PA15": 0}, {"PA15": 1})            # 길게
    n.timers[-1]()
    assert ran == [["systemctl", "poweroff"]] and "stop_now" in n.calls


def _prox(a, b, c, d):
    return {"PC0": a, "PE1": b, "PB7": c, "PB4": d}


def test_lift_sensor_states(tmp_path):
    n = _Fake(tmp_path)
    assert n.lift_sensor(_prox(1, 1, 1, 1))["state"] == "down"
    assert n.lift_sensor(_prox(0, 0, 0, 0))["state"] == "up"
    m = n.lift_sensor(_prox(0, 0, 1, 0))
    assert m["state"] == "mixed" and m["odd"] == ["근접3"]
    m = n.lift_sensor(_prox(1, 1, 0, 1))
    assert m["odd"] == ["근접3"]
    assert n.lift_sensor({})["state"] is None


def test_lift_done_checks_sensors(tmp_path):
    n = _Fake(tmp_path)
    n.io = {"pins": [{"pin": k, "level": v} for k, v in _prox(0, 0, 0, 1).items()]}
    n.hw_lift_done("top")                           # 올림 끝 → 0.5초 뒤 확인
    n.timers[-1]()
    assert any("근접4" in s and "안 올라감" in s for s in n.logs)
    n.io = {"pins": [{"pin": k, "level": 1} for k in n.PROX_PINS]}
    n.hw_lift_done("bottom")
    n.timers[-1]()
    assert "모두 링 가까움" in n.logs[-1]


def test_lift_mismatch_raises_popup_alarm_and_ack_clears(tmp_path):
    n = _Fake(tmp_path)
    n.io = {"pins": [{"pin": k, "level": v} for k, v in _prox(1, 1, 1, 0).items()]}
    n.hw_lift_done("bottom")                        # 내림 끝인데 근접4 가 링 없음
    n.timers[-1]()
    assert n.lift_alarm and "근접4" in n.lift_alarm["message"] and "안 내려감" in n.lift_alarm["message"]
    n.lift_alarm_ack()
    assert n.lift_alarm is None


def test_estop_resume_waits_for_drives_reenabled(tmp_path):
    n = _Fake(tmp_path)
    n.hw_task_note("poi", name="1")
    n.nav_state = "active"
    _press(n, 1)
    n.motors = {"axis1": {"enabled": "False"}, "axis2": {"enabled": "False"}}   # 축 해제 상태
    _press(n, 0)
    n.timers[-1]()                                      # 아직 꺼짐 → 0.5초 뒤 다시
    assert ("poi_goto", "1") not in n.calls and len(n.timers) == 2
    n.motors = {"axis1": {"enabled": "True"}, "axis2": {"enabled": "True"}}     # 펌웨어가 다시 잡음
    n.timers[-1]()
    assert n.calls[-1] == ("poi_goto", "1")
