"""관리자 페이지 소리 시험 (sound_test.SoundTestMixin, 2026-12-03).

실제 소리는 내지 않는다 — aplay / amixer 를 가짜로 바꿔 부른 인자와 흐름만 본다.
"""
import importlib.util
import pathlib
import subprocess
import threading
import time
import types

import pytest

SRC = pathlib.Path(__file__).resolve().parent.parent / "und_amr_bringup" / "sound_test.py"
_spec = importlib.util.spec_from_file_location("sound_test", SRC)
st_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(st_mod)


class FakeProc:
    """aplay 흉내. hold 가 켜져 있으면 terminate 될 때까지 '재생 중' 이다."""
    log = []

    def __init__(self, args, **kw):
        self.args = args
        self.returncode = None
        self._end = threading.Event()
        FakeProc.log.append(args)
        if not FakeProc.hold:
            self.returncode = FakeProc.rc
            self._end.set()

    def communicate(self, timeout=None):
        if not self._end.wait(timeout):
            raise subprocess.TimeoutExpired(self.args, timeout)
        return b"", FakeProc.err

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = -15
        self._end.set()

    kill = terminate


@pytest.fixture
def snd(tmp_path, monkeypatch):
    FakeProc.log, FakeProc.hold, FakeProc.rc, FakeProc.err = [], False, 0, b""
    monkeypatch.setattr(st_mod.subprocess, "Popen", FakeProc)
    calls = []

    def fake_run(args, **kw):
        calls.append(args)
        out = ""
        if "sget" in args:
            out = "  Mono: Playback 70 [80%] [-12.75dB] [on]\n"
        elif "cget" in args:
            out = "  ; type=BOOLEAN\n  : values=on\n"
        return types.SimpleNamespace(returncode=0, stdout=out, stderr="")
    monkeypatch.setattr(st_mod.subprocess, "run", fake_run)

    class S(st_mod.SoundTestMixin):
        SND_DIR = str(tmp_path / "snd")
        SND_SYS_DIR = str(tmp_path / "sys")
        SND_GAP_S = 0.01
    s = S()
    s.amixer_calls = calls
    return s


def _wait(cond, t=2.0):
    t0 = time.time()
    while time.time() - t0 < t:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_list_and_tone_files_made(snd):
    ids = [x["id"] for x in snd.sound_list()]
    assert ids == list(snd.SND_TONES)                 # 시스템 음성 파일이 없으면 빠진다
    p = snd._snd_path("beep")
    assert p and pathlib.Path(p).stat().st_size > 1000
    assert snd._snd_path("../../etc/passwd") is None  # 목록 밖 이름은 경로가 없다


def test_unknown_id_rejected(snd):
    ok, msg = snd.sound_play("../../etc/passwd")
    assert not ok and FakeProc.log == []


def test_volume_clamped_and_unmuted(snd):
    assert snd.sound_volume(150)[0]
    assert ["amixer", "-c", "Generic_1", "sset", "Master", "100%", "unmute"] in snd.amixer_calls
    snd.amixer_calls.clear()
    assert snd.sound_volume(-5)[0]
    assert ["amixer", "-c", "Generic_1", "sset", "Master", "0%", "unmute"] in snd.amixer_calls
    assert not snd.sound_volume("abc")[0]


def test_play_once_uses_aux_device(snd):
    ok, _ = snd.sound_play("chime")
    assert ok
    assert _wait(lambda: snd.sound_status()["playing"] is False)
    assert len(FakeProc.log) == 1
    assert FakeProc.log[0][:4] == ["aplay", "-q", "-D", "plughw:CARD=Generic_1,DEV=0"]
    assert snd.sound_status()["count"] == 1


def test_all_plays_each_once(snd):
    snd.sound_play("all")
    assert _wait(lambda: snd.sound_status()["playing"] is False)
    assert len(FakeProc.log) == len(snd.sound_list())


def test_loop_repeats_until_stop(snd):
    snd.sound_play("beep", loop=True)
    assert _wait(lambda: len(FakeProc.log) >= 5)
    assert snd.sound_status()["playing"] and snd.sound_status()["loop"]
    snd.sound_stop()
    assert _wait(lambda: snd.sound_status()["playing"] is False)
    n = len(FakeProc.log)
    time.sleep(0.1)
    assert len(FakeProc.log) == n                     # 멈춘 뒤 더 부르지 않는다


def test_stop_kills_long_sound_and_new_play_replaces_old(snd):
    FakeProc.hold = True
    snd.sound_play("tone1k", loop=True)
    assert _wait(lambda: snd._snd_state["proc"] is not None)
    first = snd._snd_state
    snd.sound_play("beep")                            # 앞의 것을 끊고 새로
    assert _wait(lambda: first["done"])
    snd.sound_stop()
    assert _wait(lambda: snd.sound_status()["playing"] is False)
    assert snd.sound_stop()[1] == "재생 중인 소리가 없습니다"   # 두 번 불러도 괜찮다


def test_busy_device_reported(snd):
    FakeProc.rc, FakeProc.err = 1, "aplay: main:831: 오디오 열기 오류: 장치나 자원이 동작 중".encode()
    snd.sound_play("beep", loop=True)
    assert _wait(lambda: snd.sound_status()["playing"] is False)
    assert "다른 프로그램" in snd.sound_status()["error"]
    assert len(FakeProc.log) == 1                     # 실패하면 반복하지 않는다


def test_status_parses_volume_and_jack(snd):
    d = snd.sound_status()
    assert d["volume"] == 80 and d["unmuted"] is True and d["jack"] is True
