"""관리자 페이지 '소리 시험' — AUX(헤드폰 단자) 볼륨 조절과 시험음 재생. api_node 믹스인.

2026-12-03 사용자 요청: 관리자 페이지에서 소리 크기를 바꾸고, 소리를 내고, 무한 반복도
할 수 있게. 그날 확인한 것:
  - AUX 는 내장 아날로그 카드(ALC269VC, 이름 'Generic_1', 번호 1)의 헤드폰 단자다.
    카드 번호는 HDMI 쪽과 순서가 바뀔 수 있어 이름으로 부른다.
  - 로그인 화면(gdm)의 pulseaudio 가 이 장치를 잡으면 '장치나 자원이 동작 중' 으로
    재생이 안 된다 (deploy/README.md 에 막는 법).
  - 헤드폰 단자에 꽂혀 있으면 Auto-Mute 로 본체 스피커는 꺼진다.

재생은 aplay 를 직접 부른다(pulseaudio 를 거치지 않는다). 소리 목록은 여기서 만든
시험음 몇 개와 시스템 시험 음성(/usr/share/sounds/alsa)뿐이다 — 경로를 밖에서 받지 않는다.
"""
import math
import os
import re
import struct
import subprocess
import threading
import wave


class SoundTestMixin:
    SND_CARD = "Generic_1"
    SND_DEV = "plughw:CARD=Generic_1,DEV=0"
    SND_DIR = os.path.expanduser("~/.cache/und_amr_sounds")
    SND_SYS_DIR = "/usr/share/sounds/alsa"
    SND_GAP_S = 0.4           # 반복할 때 소리 사이 쉼
    SND_PLAY_MAX_S = 30.0     # 파일 하나 재생 한도 (aplay 가 멈춰 버리는 경우 대비)
    SND_RATE = 44100

    # 만들어 쓰는 시험음: id -> (이름, [(주파수 Hz, 길이 s), ...]) — 0 Hz 는 쉼
    SND_TONES = {
        "beep":  ("삐 삐", [(880, 0.3), (0, 0.15), (880, 0.3)]),
        "chime": ("차임 (도미솔도)", [(523, 0.25), (659, 0.25), (784, 0.25), (1047, 0.5)]),
        "alarm": ("경보", [(1000, 0.15), (600, 0.15)] * 4),
        "sweep": ("스윕 (낮은음→높은음)", [(200 + 40 * k, 0.03) for k in range(40)]),
        "tone1k": ("1kHz 연속음 (2초)", [(1000, 2.0)]),
    }
    SND_SYS = {
        "front_center": ("음성: Front Center", "Front_Center.wav"),
        "front_left": ("음성: Front Left (왼쪽)", "Front_Left.wav"),
        "front_right": ("음성: Front Right (오른쪽)", "Front_Right.wav"),
    }

    # ------------------------------------------------------------ 목록
    def _snd_tone_file(self, sid):
        """시험음 파일 경로. 없으면 만든다."""
        path = os.path.join(self.SND_DIR, sid + ".wav")
        if os.path.exists(path):
            return path
        os.makedirs(self.SND_DIR, exist_ok=True)
        frames = []
        for f, d in self.SND_TONES[sid][1]:
            n = int(self.SND_RATE * d)
            for i in range(n):
                env = min(1.0, i / 400.0, (n - i) / 400.0)     # 딸깍 소리 없게 앞뒤를 부드럽게
                x = math.sin(2 * math.pi * f * i / self.SND_RATE) if f else 0.0
                frames.append(struct.pack("<h", int(30000 * env * x)))
        tmp = path + ".tmp"
        w = wave.open(tmp, "wb")
        try:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(self.SND_RATE)
            w.writeframes(b"".join(frames))
        finally:
            w.close()
        os.replace(tmp, path)
        return path

    def sound_list(self):
        out = [{"id": k, "name": v[0]} for k, v in self.SND_TONES.items()]
        for k, (name, fn) in self.SND_SYS.items():
            if os.path.exists(os.path.join(self.SND_SYS_DIR, fn)):
                out.append({"id": k, "name": name})
        return out

    def _snd_path(self, sid):
        if sid in self.SND_TONES:
            return self._snd_tone_file(sid)
        if sid in self.SND_SYS:
            p = os.path.join(self.SND_SYS_DIR, self.SND_SYS[sid][1])
            return p if os.path.exists(p) else None
        return None

    # ------------------------------------------------------------ 볼륨
    def _snd_amixer(self, *args):
        r = subprocess.run(["amixer", "-c", self.SND_CARD] + list(args),
                           capture_output=True, text=True, timeout=3)
        return r.returncode, r.stdout + r.stderr

    def sound_volume(self, vol):
        """AUX 볼륨 0~100 %. Master 로 조절하고 헤드폰·PCM 은 100 %, 음소거 해제."""
        try:
            v = int(round(float(vol)))
        except (TypeError, ValueError):
            return False, "볼륨은 0 ~ 100 숫자로 주세요"
        v = max(0, min(100, v))
        try:
            # 소리 버튼으로 꺼 둔 상태면 볼륨만 바꾸고 음소거는 그대로 둔다 (2026-12-04, hw_inputs.py)
            muted = getattr(self, "_snd_muted_saved", lambda: False)()
            for args in (("sset", "Master", "%d%%" % v, "mute" if muted else "unmute"),
                         ("sset", "Headphone", "100%", "unmute"),
                         ("sset", "PCM", "100%")):
                rc, out = self._snd_amixer(*args)
                if rc != 0:
                    return False, "볼륨을 못 바꿨습니다: %s" % out.strip()[:120]
        except (OSError, subprocess.SubprocessError) as e:
            return False, "볼륨을 못 바꿨습니다: %s" % e
        return True, "볼륨 %d%%" % v

    def _snd_get_volume(self):
        try:
            rc, out = self._snd_amixer("sget", "Master")
        except (OSError, subprocess.SubprocessError):
            return None, None
        m = re.search(r"\[(\d+)%\](?:.*\[(on|off)\])?", out)
        if rc != 0 or not m:
            return None, None
        return int(m.group(1)), (m.group(2) != "off")

    def _snd_jack(self):
        try:
            rc, out = self._snd_amixer("cget", "iface=CARD,name=Headphone Jack")   # CARD 종류라 iface 를 꼭 붙인다
        except (OSError, subprocess.SubprocessError):
            return None
        m = re.search(r":\s*values=(on|off)", out)
        return None if (rc != 0 or not m) else m.group(1) == "on"

    # ------------------------------------------------------------ 재생
    def sound_play(self, sid, loop=False):
        """sid 하나(또는 'all' = 목록 전부 차례로)를 한 번 또는 끝없이 재생한다."""
        ids = [s["id"] for s in self.sound_list()]
        if sid != "all" and sid not in ids:
            return False, "없는 소리입니다: %s" % sid
        self.sound_stop()
        st = {"id": sid, "loop": bool(loop), "stop": threading.Event(),
              "proc": None, "count": 0, "err": "", "done": False}
        self._snd_state = st
        threading.Thread(target=self._snd_run, args=(st, ids), daemon=True).start()
        name = "전체 차례로" if sid == "all" else next(
            s["name"] for s in self.sound_list() if s["id"] == sid)
        return True, "%s 재생%s" % (name, " (무한 반복)" if loop else "")

    def _snd_run(self, st, ids):
        seq = ids if st["id"] == "all" else [st["id"]]
        try:
            while not st["stop"].is_set():
                for sid in seq:
                    if st["stop"].is_set():
                        break
                    path = self._snd_path(sid)
                    if path is None:
                        st["err"] = "소리 파일이 없습니다: %s" % sid
                        return
                    p = subprocess.Popen(["aplay", "-q", "-D", self.SND_DEV, path],
                                         stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
                    st["proc"] = p
                    # 띄우는 사이에 정지가 들어왔으면 sound_stop 은 p 를 못 봤다 — 여기서 끊는다
                    # (안 그러면 SND_PLAY_MAX_S 까지 계속 울린다, test_sound 에서 잡힘)
                    if st["stop"].is_set():
                        p.terminate()
                    try:
                        _, err = p.communicate(timeout=self.SND_PLAY_MAX_S)
                    except subprocess.TimeoutExpired:
                        p.kill()
                        _, err = p.communicate()
                    if st["stop"].is_set():
                        return
                    if p.returncode != 0:
                        msg = (err or b"").decode("utf-8", "replace").strip()
                        if "busy" in msg or "동작 중" in msg:
                            msg = ("AUX 장치를 다른 프로그램이 쓰고 있습니다 "
                                   "(로그인 화면 pulseaudio 등, deploy/README.md 참고)")
                        st["err"] = msg[:200] or "재생 실패 (aplay %d)" % p.returncode
                        return
                    st["count"] += 1
                    st["stop"].wait(self.SND_GAP_S)
                if not st["loop"]:
                    return
        finally:
            st["done"] = True
            st["proc"] = None

    def sound_stop(self):
        st = getattr(self, "_snd_state", None)
        if st is None or st["done"]:
            return True, "재생 중인 소리가 없습니다"
        st["stop"].set()
        p = st.get("proc")
        if p is not None and p.poll() is None:
            p.terminate()
        return True, "멈췄습니다"

    def sound_status(self):
        vol, on = self._snd_get_volume()
        st = getattr(self, "_snd_state", None)
        playing = st is not None and not st["done"]
        return {"ok": vol is not None, "volume": vol, "unmuted": on,
                "jack": self._snd_jack(), "device": self.SND_DEV,
                "playing": playing,
                "id": st["id"] if st else None,
                "loop": bool(st and st["loop"]),
                "count": st["count"] if st else 0,
                "error": st["err"] if st else "",
                "sounds": self.sound_list()}
