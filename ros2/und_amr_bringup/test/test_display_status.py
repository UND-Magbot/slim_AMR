"""로봇 화면 안내 상태 (2026-12-04, display_status.py).

사용자 요청 상태: 이동중, 충전중, 대기중, A목적지 이동중, 렉 진입중, 렉 올리는중, 내리는중.
"""
import pytest

from und_amr_bringup.display_status import display_state, josa_ro, place_name, toward


def st(**kw):
    base = {"estop": False, "lift": "bottom", "lift_alarm": None, "job": {"state": "idle"},
            "route": {"state": "idle"}, "cdock": {"state": "idle"}, "cleave": {"state": "idle"},
            "rco": {"state": "idle"}, "nav_state": "idle", "blocked": False, "task_name": None,
            "battery": {"soc": 60, "state": "discharging"}}
    base.update(kw)
    return display_state(base)


def test_idle():
    d = st()
    assert d["mode"] == "idle" and d["title"] == "대기 중" and d["battery"] == 60


def test_charging():
    d = st(battery={"soc": 82, "state": "charging"})
    assert d["mode"] == "charging" and d["title"] == "충전 중" and "82%" in d["sub"] and d["charging"]


def test_moving_to_named_point():
    d = st(nav_state="active", task_name="3")
    assert d["mode"] == "moving" and d["title"] == "이동 중" and d["dest"] == "3번 지점으로"


def test_moving_without_name():
    d = st(nav_state="sending")
    assert d["mode"] == "moving" and d["dest"] is None


def test_route_going_shows_target():
    d = st(route={"state": "going", "a": "3", "b": "1", "target": "B"}, nav_state="active")
    assert d["dest"] == "1번 지점으로"
    d = st(route={"state": "waiting", "a": "3", "b": "충전소1", "target": "B"})
    assert d["mode"] == "waiting" and "충전소1로" in d["sub"]


@pytest.mark.parametrize("js,mode,title", [
    ("moving", "to_rack", "렉으로 이동 중"), ("looking", "to_rack", "렉으로 이동 중"),
    ("staging", "rack_enter", "렉 진입 중"), ("entering", "rack_enter", "렉 진입 중"),
    ("exiting", "rack_exit", "렉에서 나오는 중")])
def test_rack_job(js, mode, title):
    d = st(job={"state": js, "poi": "대차1"}, nav_state="active")
    assert d["mode"] == mode and d["title"] == title
    if mode == "to_rack":
        assert d["dest"] == "대차1로"


def test_lift_up_and_down_win_over_everything_but_estop():
    assert st(lift="up", nav_state="active")["title"] == "렉 올리는 중"
    assert st(lift="down", job={"state": "entering"})["title"] == "렉 내리는 중"
    assert st(lift="up", estop=True)["mode"] == "estop"


def test_route_lift_command_before_motion_seen():
    d = st(lift="top", route={"state": "lifting", "lift": {"cmd": "down"}})
    assert d["mode"] == "lift_down"


def test_carrying_badge():
    assert st(lift="top", nav_state="active")["carrying"] is True
    assert st(lift="bottom")["carrying"] is False


def test_charger_steps():
    assert st(cdock={"state": "moving", "poi": "충전소1"})["dest"] == "충전소1로"
    assert st(cdock={"state": "backing", "poi": "충전소1"})["mode"] == "docking"
    assert st(cleave={"state": "leaving"}, nav_state="sending")["mode"] == "charger_out"


def test_rack_carry_out():
    assert st(lift="top", rco={"state": "leaving"}, nav_state="sending")["mode"] == "rack_out"


def test_blocked_note_only_while_moving():
    assert "장애물" in st(nav_state="active", blocked=True)["sub"]
    assert "장애물" not in st(blocked=True)["sub"]


def test_estop_and_lift_alarm():
    assert st(estop=True, nav_state="active")["title"] == "비상정지"
    assert st(lift_alarm={"msg": "x"})["mode"] == "error"


@pytest.mark.parametrize("w,j", [("3번 지점", "으로"), ("충전소1", "로"), ("대차1", "로"),
                                 ("창고", "로"), ("입구", "로"), ("출구 앞", "으로"),
                                 ("물류실", "로"), ("A", "로"), ("", "로")])
def test_josa(w, j):
    assert josa_ro(w) == j


def test_place_name():
    assert place_name("2") == "2번 지점" and place_name("대차1") == "대차1" and place_name(None) is None
    assert toward(None) is None
