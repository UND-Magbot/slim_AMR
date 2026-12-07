# slim AMR — 관제(RCS) 연동 안내 (2026-12-07)

관제(RCS)를 slim 용으로 고칠 때 읽는 문서다. 세 부분으로 되어 있다.

1. 지금 로봇이 가진 HTTP API — 지금 바로 붙일 수 있는 것
2. 새 통신 방식 제안 — 관제를 고치면서 같이 정할 것
3. 기존 RCS_LG 가 로봇(AutoXing)에 보내던 호출 — [참고_RCS_LG_로봇호출명세.md](참고_RCS_LG_로봇호출명세.md)

> 결론부터: slim 관제는 AutoXing 호환(로봇을 폴링하는 방식)으로 맞추지 않고, **로봇이 관제에 먼저 접속해 작업 단위 명령을 받고 진행을 알리는 방식**으로 바꾸는 것을 제안한다(2장). 결정은 관제 수정과 함께 한다. 그 전까지 로봇 쪽 통신 코드는 바꾸지 않는다.

---

## 1. 지금 로봇 HTTP API

- 주소 `http://<로봇 IP>:8090`. 인증 없음. 응답은 JSON(UTF-8), CORS 허용. 웹 관리 화면도 같은 주소(`/`).
- 명령은 보내기만 하고 바로 `{"ok": true|false, "message": "..."}` 를 돌려준다(거절이면 HTTP 409/400). 결과는 상태 API 를 다시 읽어 확인한다.
- 좌표는 지도(map) 기준 m, 방향 yaw 는 rad(반시계 +). 지도는 로봇 SLAM 지도 하나(현재 `map_1204_1433`).

### 1-1. 상태 읽기 (GET)

| 경로 | 내용 · 주요 필드 |
|---|---|
| `/display/status` | **한 번에 보는 요약** (로봇 화면 안내와 같은 값). `mode`, `title`, `dest`(목적지 이름), `sub`, `carrying`(렉 들고 있음), `battery`(%), `charging`, `blocked`(장애물로 멈춤). `mode` 값: `idle` 대기 · `moving` 이동 · `to_rack` 렉으로 이동 · `rack_enter` 렉 진입 · `rack_exit` 렉에서 나옴 · `rack_out` 렉 싣고 나옴 · `lift_up` / `lift_down` · `to_charger` · `docking` · `charger_out` · `charging` · `waiting` · `estop` · `error` |
| `/chassis/pose` | `map.x`, `map.y`, `map.yaw`(지도 기준 위치), `linear_velocity`, `angular_velocity` |
| `/nav/status` | `state`(`idle`/`sending`/`active`/`done`/`failed`/`canceled`), `message`, `target`, `speed`, `loc_mon.score`(위치 신뢰 0~1, 0.30 미만이면 출발 거부), `blocked_s`(장애물로 멈춘 시각) |
| `/job/status` | 렉 작업. `state`: 진행 중 `moving` `looking` `staging` `entering` `preflip` `exiting` `exit_fix`, 끝 `done` `failed` `canceled` `idle`. `message`, `poi`, `cart` |
| `/route/status` | 두 지점 왕복. `state`: 진행 중 `going` `waiting` `retry` `lifting` `docking`, 끝 `done` `failed` `canceled` `idle`. `busy`, `lap`, `legs` |
| `/charger/status` | 충전소 도킹. `state`: 진행 중 `moving` `aligning` `maneuver` `backing`, 끝 `done` `failed` `canceled`, `busy`, `message` |
| `/chassis/status` | `emergency_stop_pressed`, `control_mode`(`auto`/`manual`), `lift`(`top`/`bottom`/`up`/`down`/`stopped`), `lift_alarm`, `motors_ok`, `motors`(축별) |
| `/battery-state` | `soc`(%), `voltage`, `current`, `state`(`charging`/`discharging`/`idle`), `time_to_empty_min` 등 (BMS) |
| `/pois` | 지점 목록. 항목: `name`, `x`, `y`, `yaw`, `kind`(`point` 지점 · `cart` 대차(렉) · `charger` 충전소), `standoff`, `cart`(렉 규격 이름) |
| `/map/info`, `/map.png` | 지도 크기 · 해상도 · 원점, 지도 그림 |
| `/io` | STM 입력(근접센서 · ESTOP · 버튼)과 리프트 센서 판정 |
| `/device/info` | 기기 정보(모델 · 하드웨어) |

### 1-2. 명령 (POST, 본문 JSON)

| 경로 | 본문 | 하는 일 |
|---|---|---|
| `/pois/goto` | `{"name":"3"}` | 지점으로 이동 (직선 도착 · 출발 정렬 · 충전소면 대기 자리까지 포함) |
| `/nav/goto` | `{"x":..,"y":..,"yaw":..}` | 좌표로 이동 |
| `/nav/cancel` | `{}` | 이동 취소 |
| `/job/start` | `{"poi":"대차1"}` | 렉 진입 작업 (대기 자리 → 렉 확인 → 돌아서 후진 진입). 끝나면 `/job/status` `done` |
| `/job/exit` | `{}` | 렉에서 곧게 빠져나오기 (렉을 내린 뒤) |
| `/job/cancel` | `{}` | 렉 작업 취소 |
| `/lift/up`, `/lift/down`, `/lift/stop` | `{}` | 리프트. 끝은 `/chassis/status` `lift` 가 `top`/`bottom`. 근접센서가 안 맞으면 `lift_alarm` |
| `/lift/alarm/ack` | `{}` | 리프트 오류 확인 |
| `/charger/dock` | `{"name":"충전소1"}` | 충전소 후진 도킹 (충전 전류 확인까지) |
| `/charger/cancel` | `{}` | 도킹 취소 |
| `/route/start` | `{"a":"3","b":"1","repeat":1,"dwell":0,"lift":false}` | 두 지점 왕복 (시험용, `repeat` 0 = 무한) |
| `/route/cancel` | `{}` | 왕복 멈춤 |
| `/services/stop` | `{}` | 모두 정지 (이동 · 작업 · 리프트) |
| `/services/estop` | `{"enable":true}` | 소프트웨어 비상정지 켜기/끄기 (하드웨어 ESTOP 과 별도) |
| `/localization/manual` | `{"x":..,"y":..,"yaw":..}` | 위치 다시 잡기 (SLAM 멈춤 — 풀 때 `/localization/release`) |
| `/localization/auto` | `{"radius":2.0,"apply":true}` | 주변에서 맞는 위치 찾아 적용 |
| `/nav/speed` | `{"speed":0.6}` | 주행 속도 m/s |

### 1-3. 지금 API 로 렉 운반 한 건 (12/04 시나리오 시험과 같은 순서)

1. `POST /job/start {"poi":"대차1"}` → `/job/status` 가 `done` 이 될 때까지 읽기 (12/04 실측 65~68초)
2. `POST /lift/up` → `/chassis/status` `lift` 가 `top` (10초)
   - 이때 로봇이 스스로 렉 크기만큼 차체를 넓히고 렉 다리 · 반사 점을 스캔에서 뺀다.
3. `POST /pois/goto {"name":"3"}` → `/nav/status` `done`
   - 렉 자리에서 출발하면 로봇이 먼저 렉 축을 따라 약 1m 곧게 나온 뒤 간다.
4. `POST /lift/down` → `lift` 가 `bottom`
5. `POST /job/exit` → `/job/status` `done` (렉에서 빠져나옴)
6. `POST /charger/dock {"name":"충전소1"}` → `/charger/status` `done`

12/04 8 · 9차: 대차1 → 3 ↔ 1 왕복 1회 성공 (전체 215초 · 207초).

---

## 2. 새 통신 방식 제안 (관제 수정과 함께 결정)

### 2-1. 왜 바꾸나
- 예전 관제는 AutoXing 로봇 펌웨어를 바꿀 수 없어 **관제가 로봇에 접속해 2초 · 0.5초마다 묻는** 방식이었다. LTE · 사설망에서 서버 → 로봇 접속이 어렵고(07 LTE 문서), 로봇마다 감시 스레드가 필요했다.
- 예전 관제는 렉 작업 하나를 진입점 이동 → 렉 정렬(재시도) → 잭 → 이탈 → 하차 지점 → 잭 → 이탈로 **잘게 쪼개 지시**했다. slim 은 이 단계를 로봇이 직접 한다(렉 진입 · 렉 든 채 나오기 · 충전 도킹). 관제가 쪼개면 오히려 느리고 부정확하다.
- slim 관제는 slim 전용이다. 두 쪽 다 우리가 만든다.

### 2-2. 제안
1. **로봇이 관제로 먼저 접속** (WebSocket 하나, 예: `ws://관제:8002/robot/ws`)
   - 로봇 설정에 관제 주소 · 로봇 이름 · 인증 키.
   - 끊기면 로봇이 1 → 2 → … 최대 10초 간격으로 다시 접속.
   - 접속하자마자 로봇이 `hello`(이름 · 지도 · 현재 상태 · 진행 중 작업)를 보낸다.
2. **메시지 모양**: JSON 한 줄 `{"type": "...", "id": "...", "data": {...}}`
3. **관제 → 로봇 명령** (명령마다 관제가 `id` 를 붙임, 같은 `id` 가 다시 오면 다시 실행하지 않음)

   | type | 예 |
   |---|---|
   | `job` | `{"kind":"carry","from":"대차1","to":"3"}` (가져가서 내려놓기), `{"kind":"goto","to":"1"}`, `{"kind":"charge","to":"충전소1"}`, (노드바이노드 도입 뒤) `{"kind":"goto","via":["W3","W5"],"to":"1"}` |
   | `cancel` · `pause` · `resume` | 작업 취소 · 일시정지 · 이어서 |
   | `lift` | 점검용 리프트 단독 |
   | `set_pose` | 위치 다시 잡기 |
   | `config` | 속도 등 |

4. **로봇 → 관제 알림**

   | type | 내용 |
   |---|---|
   | `ack` | 명령 받음 / 거절(이유) |
   | `progress` | 작업 단계가 바뀔 때마다 — 단계 이름은 1-1 `/display/status` 의 `mode` 와 같게 (예: `to_rack` → `rack_enter` → `lift_up` → `rack_out` → `moving` → `lift_down` → `rack_exit`) |
   | `done` / `failed` | 작업 끝 / 실패 이유 |
   | `state` | 바뀔 때 바로 + 평소 1초마다: 위치, 배터리 · 충전, 리프트, 렉 운반, 비상정지, 장애물로 멈춤(몇 초째), 위치 신뢰, 현재 지도 |
   | `alarm` | 모터 이상, 리프트 센서 불일치, 위치 틀어짐 등 |

5. **온라인** = 연결이 열려 있고 하트비트(`state`)가 온다. 재접속 때 로봇이 진행 중 작업 상태를 먼저 알린다(관제의 부팅 · 재시작 복구가 단순해짐).
6. 시험: 로봇 쪽에 가짜 관제, 관제 쪽에 가짜 로봇을 두고 각자 시험한 뒤 붙인다.

### 2-3. 관제 수정 때 정할 것
- **지점(POI)의 원본**: 예전 관제는 관제 DB(맵 편집기)가 원본이고 로봇에 써 넣었다. 지금 slim 은 로봇 웹 화면이 원본. 제안: 로봇이 여러 대가 되면 관제가 원본, 로봇은 받아서 쓴다.
- **작업 단위**: 렉 작업을 "가져가서 내려놓기" 한 명령으로 줄지(제안), 들기 · 이동 · 내리기를 따로 줄지.
- **안전 거리(서행 · 정지)**: 예전 관제는 서버가 판정해 로봇 속도를 0 으로 밀어 넣었다. 제안: 로봇 쪽에서 판정(반응이 빠르고 통신이 끊겨도 안전).
- **경유지(W) 노드바이노드 주행**: 예전 관제는 경유지 좌표열을 이동 명령에 실었다. 제안: 경유지 이름 목록만 보내고 로봇이 따라감. 로봇 쪽 노드바이노드 주행은 별도 계획 뒤 구현.

---

## 3. 참고
- 기존 RCS_LG 가 로봇에 보내던 모든 호출(요청 · 응답 필드 · 주기 · 순서): [참고_RCS_LG_로봇호출명세.md](참고_RCS_LG_로봇호출명세.md) — RCS_LG 코드를 읽고 정리한 것(2026-12-07, 브랜치 field/deploy-20261106).
- 로봇 쪽 작업 기록: [인수인계_2026-11-23.md](인수인계_2026-11-23.md), [일일업무보고_2026-12-04.md](일일업무보고_2026-12-04.md)
