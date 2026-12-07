# 참고: 기존 RCS_LG 가 로봇(AutoXing)에 보내던 호출 명세

> 2026-12-07 RCS_LG(브랜치 field/deploy-20261106) BackEnd 코드를 읽고 정리한 것. 파일:줄 은 그 저장소 BackEnd/app 기준.
> slim 관제를 고칠 때 "예전 관제가 로봇에 무엇을 기대했는지" 보는 참고용이다. slim 로봇은 이 API 를 따르지 않는다 — [관제연동_로봇API.md](관제연동_로봇API.md) 참고.


기준 경로: `BackEnd/app/` (아래에서는 `app/`로 줄여 씀). 파일은 수정하지 않았습니다.

표기
- **[필수]**: 배차(호출→R 적재→J 하차→충전), 온라인 판정, 부팅 복구가 동작하려면 반드시 구현해야 함
- **[권장]**: 없어도 동작은 하지만 기능이 줄거나 로그·폴백 경로로 빠짐
- **[관리]**: 관리자 화면, 맵핑, 튜닝용

---

## 0. 공통 전제와 주의사항

- **베이스 URL**: `http://{robot_ip}:8090`. 로봇 식별 키는 DB `robots.ip_address`이고, 모든 호출이 IP 기준입니다.
- **인증 헤더가 일정하지 않음.** 세 가지 방식이 섞여 있습니다.
  - 헤더 없음: `jack_service`, `estop`, `safety_zone` 대부분
  - `Secret: <secret>`: `robot_map_service._request`(`robot_map_service.py:36-44`), `robot_live_service._get`
  - `Authorization: Secret <secret>`: `map.py:746`, `map.py:1329`, `robot.py:1033`
  - 값은 `DEFAULT_SECRET`(값은 RCS_LG 코드 참고, 여기 적지 않음)(`routers/robot.py:39`)입니다.
  - **인증을 요구하지 않거나, 무엇이 와도 받아주도록** 만들어야 합니다.
- **응답 본문은 반드시 JSON이어야 함.** `robot_get`/`robot_post`/`robot_patch`(`services/jack_service.py:439-478`)는 `raise_for_status()` 뒤에 `r.json()`을 호출합니다. 2xx라도 본문이 비어 있으면 JSON 디코드 예외가 납니다. 예를 들어 `jack_up`이 실패로 처리되어 픽업 전체가 실패합니다.
  - `/services/jack_up`, `/services/jack_down`, `PATCH /chassis/moves/current` 같은 곳도 최소 `{}`를 돌려주세요.
  - `robot_map_service._request`만 204나 빈 본문을 `{}`로 처리합니다(`robot_map_service.py:53-54`).
- **재시도 정책**(`jack_service.py:439-471`): GET/POST는 ConnectionError나 Timeout일 때만 3초 간격으로 최대 3회 재시도합니다. HTTP 4xx/5xx는 바로 예외입니다. `HTTP_TIMEOUT = 15`초(`jack_service.py:16`).
- **사용하지 않는 필드**: `rack_area_id`, `target_accuracy`, `use_target_zone`, 그리고 move 요청의 `properties`는 코드 어디에서도 보내지 않습니다(전수 grep). 받아도 무시해도 됩니다.

---

## A) 이동 (moves) — [필수]

### A-1. `POST /chassis/moves`
- **보내는 곳**
  - `create_move`: `services/jack_service.py:485-524`, 본문 구성은 505-512
  - 직접 POST: `routers/robot.py:1208`, `routers/robot.py:1244`(충전소 복귀 버튼)
- **사전 조건**: `robot_post`가 경로가 `/chassis/moves`이면 `_motion_guard`를 거칩니다(`jack_service.py:455-457`). 잭 멈춤이 확인되지 않은 상태면 WS `/jack_state`를 다시 읽고(`_wait_jack_still`, 871-889), 확인될 때만 보냅니다.
- **공통 본문**
  ```json
  {"creator":"rcs","type":"<type>","target_x":<float m>,"target_y":<float m>,"target_ori":<float rad>, ...extra}
  ```
- **type별 변형**

| type | 추가 필드 | 쓰는 곳 |
|---|---|---|
| `standard` | 없음 | 일반 이동, 진입점(`<이름>-1`) 2단계, 랙 이탈 전진(현재 heading 그대로 1.2m 또는 `RACK_ESCAPE_M` 앞, `dispatch_service.py:3765-3772`, `2298-2306`), 제자리 회전 폴백(현재 x,y와 새 ori, `dispatch_service.py:816`) |
| `along_given_route` | `route_coordinates`: **문자열** `"x0,y0,x1,y1,...,xn,yn"`(소수 4자리, 첫 점이 로봇 현재 위치, 마지막 점이 목표), `detour_tolerance`: float m(기본 0.0) | 경유지(W*) 경로 주행. 조립은 `waypoint_route.py:608-626`, 기본값은 `waypoint_route.py:44,71`, `routers/settings.py:463-466`. 설정으로 `route_move_type="standard"`도 가능하며, 이때도 `route_coordinates`는 실려 갑니다 |
| `align_with_rack` | 없음 | 랙(R/standby) 정렬 진입. `jack_service.py:1342`, `dispatch_service.py:1048-1051`. route 필드를 실어도 펌웨어가 무시한다는 주석이 `dispatch_service.py:884-887`에 있음 |
| `to_unload_point` | 없음 | 랙을 든 상태로 J 하차 지점 진입(`dispatch_service.py:3724`), 강제 복귀·스케줄러 랙 반납(`jack_service.py:294`, `scheduler.py:173`, `routers/robot.py:1096`) |
| `charge` | `charge_retry_count`: int(3 또는 5) | 충전 도킹. 5는 `dispatch_service.py:1310-1315, 3875`, 3은 `scheduler.py:349`, `jack_service.py:1859`, `routers/robot.py:1244-1251` |

- **읽는 응답**: `resp["id"]`(move id, int)만 읽습니다(`jack_service.py:516`). 펌웨어는 201을 준다고 문서화되어 있고, 코드는 2xx면 모두 성공으로 봅니다.
- **에러 처리**
  - HTTP 400이면 5초 쉬고 최대 5회 재시도합니다(`jack_service.py:517-520`).
  - 그 밖의 오류는 `safe_move`가 `retry_delay=5`초로 재발행합니다. `max_attempts`는 기본 200, 호출부마다 2·3·6·8·12·30으로 다릅니다(`jack_service.py:561-639`).
- **주의**: 새 move가 오면 이전 move를 취소하는 동작을 전제로 합니다(`robot.py:1177-1181` 주석).

### A-2. `GET /chassis/moves/{id}` — 완료 폴링 [필수]
- **호출 위치**: `wait_move`(`jack_service.py:642-664`), `routers/robot.py:1228`
- **주기**: `POLL_INTERVAL = 0.5`초, 짧은 이동은 `POLL_INTERVAL_SHORT = 0.2`초(`jack_service.py:66,71`). 충전소 복귀 버튼 경로만 2초 주기, 최대 300초(`robot.py:1186-1187`).
- **읽는 필드**
  - `state`: 문자열. `"succeeded"`, `"failed"`, `"cancelled"`이면 종료. 그 외(`"moving"` 등)는 계속 폴링합니다.
  - `fail_reason`: int 코드. 로그용이며 코드표는 `jack_service.py:533-547`(예: 17=충전 케이블 연결됨, 100~105=충전 관련, 500~504=랙 관련).
  - `fail_reason_str`: 문자열, 로그용.
  - `fail_message`: 문자열, 로그와 상태 메시지용.
- **타임아웃**: 기본 `MOVE_TIMEOUT = 180`초(`jack_service.py:72`). 호출부에서 40·60·90·120·300초 또는 경로 길이 기반 `route_timeout`으로 바꿉니다. 시간이 넘으면 `{"state":"timeout"}`으로 보고 `safe_move`가 재발행합니다.
- **cancelled 처리**: 일시정지(pause)로 생긴 `cancelled`면 같은 이동을 재시도합니다. 그 밖의 `cancelled`는 그대로 반환합니다(`jack_service.py:622-629`).
- **404 등 HTTP 오류**: 재시도 대상이 아니라 바로 예외가 되고, `safe_move`가 move를 새로 만듭니다.

### A-3. `GET /chassis/moves/current` [필수]
- **호출 위치**
  - 잭 명령 전 "이동 중인가" 확인: `_ensure_not_moving`(`jack_service.py:892-912`). 0.5초 간격, 최대 10초.
  - 안전존: `safety_zone.py:524-544`. 1초 캐시, 타임아웃 3초.
  - `wait_robot_idle`: `jack_service.py:1403-1421`
  - 태블릿 quick-status: `robot.py:64`
  - 목표 조회: `robot.py:620-629`
- **읽는 필드**: `state`(`"moving"`인지 판단), `type`(안전존이 `align_with_rack`/`charge`/`to_unload_point`이면 판정 제외, `safety_zone.py:174`), `target_x`, `target_y`
- **이동이 없을 때는 404를 기대**합니다. 404면 "이동 없음 = idle"로 봅니다(`jack_service.py:899-900, 1410-1412`; `robot.py:621-622`). 200이면서 state가 `succeeded`/`failed`/`cancelled`/`""`인 경우도 idle로 처리합니다.

### A-4. `PATCH /chassis/moves/current` 본문 `{"state":"cancelled"}` [필수]
- **호출 위치**: `cancel_current_move`(`jack_service.py:1054-1055`, `robot_patch`이므로 응답 JSON 필요), `robot.py:606-608, 785-788, 945-948`
- **쓰는 흐름**: 일시정지(`jack_service.py:368-376`), 강제 종료(`dispatch_service.py:171, 1891`), 부팅 후 세션 복구(`dispatch_service.py:2929, 3037`), stop-all, 잭 테스트 취소
- **타임아웃**: 기본 15초, 복구 경로는 3~5초. 실패해도 대부분 무시하고 진행합니다.

---

## B) 잭과 랙 — [필수], 랙 감지는 [관리]

### B-1. `POST /services/jack_up`, `POST /services/jack_down` [필수]
- **호출 위치**: `jack_service.py:940-959`(up), `962-979`(down). 본문은 `{}`이고 응답은 JSON 필수, 내용은 읽지 않습니다.
- **순서**
  1. `GET /chassis/moves/current`로 이동 중이 아님을 확인
  2. POST
  3. WS `/jack_state`로 완료 대기(B-3)
  4. 속도 갱신: `POST /robot-params`(F-4)
- **잭 완료 판정**: `progress ≥ 0.95`(up) 또는 `≤ 0.05`(down)이면서 `state`가 `"jacking"`으로 시작하지 않아야 합니다. 상한 25초, 못 보면 추가로 15초 동안 반복 조회합니다(`jack_service.py:676-684, 734-791, 915-932`).
- **잭다운 완료를 확인하지 못한 경우**: 이후 이동 명령을 막습니다(JackBusy). 배송 워커도 멈춥니다(`dispatch_service.py:3747-3751`).
- **고정 대기**: 잭 동작 뒤 `JACK_SETTLE_SEC = 8`초(`dispatch_service.py:42`) 또는 `JACK_WAIT_SEC = 10`초(`jack_service.py:1148`)를 추가로 기다립니다.
- **잭이 이미 올라간 상태에서 `align_with_rack`이 오면** `"jack is in up state"`로 실패하는 펌웨어 동작을 전제로 한 주석이 있습니다(`dispatch_service.py:2924`).

### B-2. 랙 사양 `GET` / `PATCH /system/settings/user` [필수: align_with_rack 매칭용]
- **PATCH 본문**: `{"rack.specs": [ {width, depth, margin:[4 floats], alignment:"center", alignment_margin_back, extra_leg_offset, leg_shape:"other"|"round", leg_size, foot_radius, cargo_to_jack_front_edge_min_distance}, ... ]}`
  - 값 정의: `constants/rack_specs.py`
  - 보내는 곳: `map.py:1453-1457`(맵 동기화), `map.py:1891-1895`(overlay 동기화), `jack_test.py:167-174`(수동)
  - 타임아웃 5초, 실패는 무시합니다.
- **GET**: 응답 dict의 `"rack.specs"` 키를 읽습니다(`jack_test.py:158-163, 177-181`, 관리용).
- **로봇 모델 → 사양 매핑**: `crawler_s300_op5`→S300, `crawler_heavy`→S600, 매핑이 없으면 S300(`rack_specs.py`의 `MODEL_TO_SPEC`). 모델명은 `/device/info`의 `device.model`에서 옵니다.

### B-3. 랙 사이즈 자동 감지 [관리]
- `POST /services/start_rack_size_detection`(본문 없음, `Content-Type: application/json`, `raise_for_status`): `rack_detect_service.py:122-127`
- `POST /services/stop_rack_size_detection`: `rack_detect_service.py:195-199`. 실패는 무시합니다.
- WS `/detected_rack` 구독(`:74-75`). 읽는 필드는 `rack_detected`(bool), `rack_box_aligned` 또는 `rack_box` 안의 `width`, `depth`(없으면 `height`)입니다(`:38-64`).

### B-4. 잭 상태 판독 `is_rack_loaded` [필수]
- `progress ≥ 0.9` 이고 `weight ≥ 10`이면 "잭 올라감"으로 봅니다(`jack_service.py:1031-1051`).
- 쓰는 곳: 부팅 시 적재 플래그 보정(`boot_recovery.py:45-88, 205-220`), 강제 종료 후속 동작(`dispatch_service.py:2380`), 재시작 복구(`2943, 2993`), `routers/dispatch.py:1421`

---

## C) 충전 — [필수]

- **충전 명령**은 `POST /chassis/moves` `type:"charge"` 하나뿐입니다. 별도 충전 서비스 API는 없습니다.
  - target은 RCS DB의 충전소 POI(C1) 좌표와 angle(rad, 독을 등지는 방향, 후진 도킹)입니다.
- **사전 접근**: 같은 맵의 `"<충전소이름>-1"` POI가 있으면 먼저 `standard` 또는 `along_given_route`로 거기까지 간 뒤 2초 쉬고 `charge`를 보냅니다.
  - `dispatch_service.py:1289-1317`, `3780-3884`, `scheduler.py:187-367`, `robot.py:1128-1258`
- **완료 판정**: **move `state == "succeeded"`만 봅니다.** 배터리 토픽으로 충전 시작을 확인하지 않습니다.
- **충전 상태 표시**: 라이브 조회에서만 판정합니다(`robot_live_service.py:64-95`).
  - `/detailed_battery_state` 또는 `/battery_state`의 `power_supply_status`가 `"charging"`/`"full"`이면 CHARGING
  - `"discharging"`/`"not_charging"`이면 IDLE
  - 그 정보가 없으면 `/planning_state`의 `action_type=="charge"` 이고 `move_state`가 idle/none/succeeded일 때 CHARGING
- **배터리 사용처**: `percentage`(0~1이면 ×100)를 DB `robot_status.battery_level`에 저장합니다(`dispatch_service.py:266-317`). 배차 후보 선정과 "충전 안 하고 이어받기"는 `min_battery`(기본 20%) 이상일 때만 합니다(`dispatch_service.py:3150-3154, 1587-1595`).
- 문서에 나오는 `GET /services/query_pose/charger_pose`(`map.py:137` 주석)는 **코드에서 호출하지 않습니다**. `jack_service.get_docking_point_coords`(`:20-54`, overlay type 9/36 해석)도 호출처가 없습니다.

---

## D) 맵과 POI

**핵심 방향**: POI(랙 R·J·standby, 충전소 C, 경유지 W*, 진입점 `X-1`, 충전소 전용 경유지 `C<n>-2`)는 **RCS DB(맵 편집기)가 원본**입니다. 로봇에서 POI를 읽어 오지 않습니다. 로봇에서는 맵 이미지·격자·SLAM 데이터만 가져오고, RCS는 overlay를 **로봇 쪽으로 써 넣습니다**.

### D-1. `GET /chassis/current-map` [필수]
- 읽는 필드는 `id`(int)뿐입니다.
- 맵이 선택되지 않았으면 404를 줘도 되고, 온라인 판정에는 영향이 없습니다(F-1).
- 호출 위치: `robot_live_service.py:179-184`, `map.py:474, 751-759, 1273, 1327-1333, 1817-1823`, `jack_service.py:23, 1221`, `boot_recovery.py:186`, `robot_map_service.py:186-187`

### D-2. `POST /chassis/current-map` 본문 `{"map_id": <int>}` [필수]
- 쓰는 곳: 부팅 복구(`boot_recovery.py:192`), 층 전환(`robot.py:521-524`), 위치 복구 2차 시도(`jack_service.py:1225-1228`), 동기화(`map.py:1275, 764-767`, `robot_map_service.py:191-192`)
- **층 전환은 `status_code != 200`이면 실패로 처리**합니다(`robot.py:523`). 201이 아니라 200을 돌려주세요.
- 재선택하면 펌웨어가 overlay를 다시 읽고 포즈를 리셋한다는 전제가 있습니다. 그래서 RCS가 포즈를 저장했다가 복원합니다(E-2).

### D-3. `/maps` 계열 (`robot_api/robot_map_service.py:80-139`)
- **`GET /maps`**: 리스트를 기대합니다. 각 항목에서 `id`, `map_name`(또는 `name`), `map_version`을 읽습니다(`map.py:873-879, 938-959, 1521-1534`). **[필수: 맵 저장과 동기화]**
- **`GET /maps/{id}`**: 읽는 필드
  - `grid_origin_x`, `grid_origin_y`, `grid_resolution`(`map.py:183-186`)
  - `overlays`: **JSON 문자열**이며, 안에 GeoJSON FeatureCollection이 들어 있습니다(`map.py:1342, 1611, 1839`; `jack_service.py:28`)
  - 상태 200을 확인합니다.
- **`GET /maps/{id}.png`**: occupancy PNG 바이트(`robot_map_service.py:118-123`, 타임아웃 30초)
- **`GET /maps/{id}/download`**: 함수만 있고 호출처는 없습니다.
- **`POST /maps/`**: 본문 `{map_name, carto_map(base64), occupancy_grid(base64 png), grid_origin_x, grid_origin_y, grid_resolution, overlays(JSON 문자열)}`, 응답에서 `id`를 읽습니다. full 동기화 폴백 경로(`map.py:1686-1702`)이며 타임아웃 120초.
- **`PUT /maps/{id}`**: 위와 같은 본문, 타임아웃 120초. 성공하면 `/services/restart_service`를 부릅니다(`map.py:1544-1566`).
- **`PATCH /maps/{id}`**: 본문 `{"overlays":"<JSON 문자열>"}`. 쓰는 곳은 `map.py:1625-1631, 1671, 1857, 1950`. **[필수: overlay 동기화]**
- **`DELETE /maps/{id}`**: 이름이 `-sync-`인 임시 맵을 지웁니다(`map.py:1647-1652`).
- `/maps/{map_name}`(GET/PUT/DELETE/PATCH)는 이름 기준 프록시이며 [관리]용입니다(`map.py:2066-2098`).

### D-4. overlay 형식 (RCS가 로봇에 써 넣는 Feature)
- **충전소** `Point`, `properties`: `{type:"9", name, dockingPointId:<36의 id>, subtype:"24v", yaw:"<정수 deg 문자열>", deviceIds:null, mapOverlay:true}`. 좌표는 C1에서 yaw 반대 방향으로 0.55m(`map.py:240-307, 145`).
- **도킹점** `Point`, `properties`: `{type:"36", name:"<C> Docking Point", dockingPointId:<9의 id>, yaw:"(deg+180)%360, 0이면 '360'"}`. 좌표는 C1 그대로.
- **랙점(Shelves Point)** `Point`, id `"shelves_<poi.id>"`, `properties`: `{type:"34", subtype:"rack", name, yaw:"<deg, 소수 2자리 문자열>", shelvesState:"0", dockViaDirection:"front", enforcePullOut:false, hasFixedLegs:false, deviceIds:null, mapOverlay:true}`.
  - 대상은 poi_type이 `jack`과 `standby`인 POI입니다(`map.py:1383-1416, 1779-1808`).
  - 문서상 `align_with_rack`이 동작하려면 이 Feature가 필수입니다.
- **가상벽** `LineString`(닫힌 고리), `properties`: `{lineType:"2", name, mapOverlay:true}`(`map.py:325-365`)
- **조명 노이즈 구역** `Polygon`, `properties`: `{regionType:"15", obstacleType:"1", blocked:false, name, mapOverlay:true}`(`map.py:390-412`)
- **병합 규칙**: 로봇에 이미 있던 Feature 중 type 9/36/34, 가상벽, regionType 15는 걷어내고 나머지는 보존한 뒤 RCS 것을 붙입니다.
- **경유지 W\***는 overlay로 보내지 않습니다. RCS가 `route_coordinates` 문자열로 만들어 move에 직접 싣습니다. 이름 규칙은 `^W\d+$`(`waypoint_route.py:259`), `^C\d+-2$`(276), 진입점 `<이름>-1`(`dispatch_service.py:583`).

### D-5. 맵핑(SLAM 생성) [관리] — 프론트가 백엔드 프록시를 거쳐 로봇을 부름
- `POST /mappings/`: 본문 `{"continue_mapping":false,"start_pose_type":"current_pose"}`, 응답에서 `id`(`frontend/app/components/ui/map/MappingModal.tsx:385-397`, 프록시 `map.py:2230`)
- `PATCH /mappings/current`: `{"state":"finished"}` 또는 `{"state":"cancelled"}`(`MappingModal.tsx:376-378, 414-416`)
- `GET /mappings/{id}`: 읽는 필드는 `name`, `thumbnail_url`, `image_url`, `grid_origin_x/y`, `grid_resolution`, `url`, `start_time`, `end_time`, `state`, `bag_id`, `bag_url`, `download_url`, `pbstream_url`, `trajectories_url`, `initial_x/y/ori`(`MappingModal.tsx:421-463`)
- 백엔드가 받은 URL들의 host만 현재 로봇 IP로 바꿔 GET합니다(`map.py:680-697, 814-859`, 타임아웃 60~180초, 3회 재시도).
  - `download_url`은 `{carto_map, occupancy_grid, grid_origin_x, grid_origin_y, grid_resolution}` 형태의 JSON이며 리스트일 수도 있습니다(`map.py:217-219`). full 동기화의 원본 데이터입니다.
- 기타 `/mappings`, `/mappings/current`의 GET/POST/PUT/DELETE/PATCH는 단순 프록시입니다(`map.py:2223-2311`). `GET /mappings/` 응답 리스트의 `state=="finished"`, `id`를 읽는 함수(`robot_map_service.py:159-168`)는 호출처가 없습니다.

---

## E) 포즈와 위치추정

### E-1. 현재 포즈 읽기는 WS `/tracked_pose`만 사용 [필수]
- `_read_tracked_pose`(`routers/map.py:700-732`)가 **호출할 때마다 새 WS를 엽니다.** 연결 타임아웃 3초, recv 타임아웃 2초, 전체 2~5초.
- 첫 `{"topic":"/tracked_pose","pos":[x,y],"ori":rad}`를 받으면 `{"position":[x,y,0],"ori":...}`로 돌려줍니다.
- 쓰는 곳: 경로 계획 시작점, 출발 정렬, 랙 이탈, 재시작 복구(`dispatch_service.py:676-701, 3046`), 감속 정지 속도 추정(`jack_service.py:1068-1084`), 회전·직선 이동 루프(0.15초 주기, `jack_service.py:2097-2235`)
- 경로강제(strict_route, 기본 켜짐)일 때 **포즈를 못 읽으면 이동하지 않습니다**(`dispatch_service.py:859-862`).
- `GET /chassis/pose`는 zone_guard만 시도합니다(`zone_guard.py:31-48`). 응답에서 `x,y`, `pose.x/y`, `pose.pos` 순으로 찾고, 실패하면 폴백합니다. 펌웨어는 help 텍스트를 준다고 문서화되어 있습니다. [선택]

### E-2. `POST /chassis/pose` 본문 `{"position":[x,y,0],"ori":<rad>}` [필수: 부팅 복구]
- 쓰는 곳
  - 부팅 및 동기화 후 충전소 기준 위치재조정: `boot_recovery.py:228-306`. 3회 재시도, 2초 간격. 충전소 POI 좌표·각도 그대로(오프셋 0), 없으면 standby POI.
  - 수동 위치재조정: `map.py:2117-2218`
  - current-map 재선택 전후 포즈 저장·복원: `map.py:735-796`
- 저장·복원 순서(`map.py:735-796`)
  1. WS로 포즈 저장
  2. `POST current-map`
  3. 1초 간격 `GET current-map`으로 반영 확인(최대 6초, 3회)
  4. 1초 쉬고 `POST /chassis/pose`

### E-3. `POST /services/start_global_positioning` [권장]
- 본문 두 가지
  - `{"use_barcode":true,"use_base_map_match":true}`: `recover_positioning`(`jack_service.py:1152-1234`). 랙 정렬 2차 시도 전, `run_route_job` 시작 시, 원격 "위치 복구" 버튼에서 사용.
  - `{}`: 층 전환(`robot.py:530`), 맵 저장 후 소스 로봇(`map.py:1005-1008`)
- 응답은 읽지 않습니다. 이후 WS `/global_positioning_state`와 `/slam/state`로 결과를 봅니다(G 참조).
- 1차 실패 시 current-map을 재선택하고 3초 쉰 뒤 다시 시도합니다. 원격 버튼 경로에서 그래도 실패하면 `POST /services/restart_service`(`robot.py:1032-1034`)를 보냅니다.

---

## F) 상태, 온라인, 장치, 비상정지, 설정, 서비스

### F-1. 온라인 판정 [필수] — `fetch_robot_live`(`robot_api/robot_live_service.py:163-221`)
1. **포트 8090에 TCP 연결을 2.5초 안에** 시도합니다. 실패하면 OFFLINE으로 끝냅니다(`:132, 153-170`).
2. `GET /chassis/current-map`(타임아웃 10초)에 **HTTP 응답이 오기만 하면** 상태코드와 무관하게 online입니다(`:176-186`).
3. `GET /device/info`(3초), `GET /device/wifi_info`(10초)가 성공해도 online입니다.
4. WS `/planning_state`, `/detailed_battery_state`, `/battery_state`를 구독하고, planning과 배터리 토픽을 하나씩 받으면 끝냅니다. 못 받으면 최대 약 10~12초 걸립니다.

- 배차 쪽 캐시(`dispatch_service.py:241-244, 320-379`): online은 15초, offline은 60초 TTL. 조회 자체가 예외로 실패하면 전부 online으로 취급합니다.
- 다른 판정 경로
  - 태블릿 quick-status: `GET /chassis/status`가 **200**이면 online(`robot.py:53-55`)
  - 맵 화면 "연결": `GET current-map`에 응답만 오면 됨(`map.py:473-479`)

### F-2. `GET /device/info` [필수: IP로 자동 등록할 때, 아니면 권장]
- 읽는 필드(`robot_live_service.py:203-214`)
  - `device.sn`: **IP 등록과 sync-live에서 필수.** 없으면 등록이 502로 실패합니다(`robot.py:283-285`).
  - `device.name`, `device.model`(rack.specs 기본값 결정), `device.nickname`, `device.platform`, 최상위 `axbot_version`
- 다른 사용처
  - 맵 저장 시 연결 가능한 로봇 확인(`map.py:115-120`, 상태 2xx, 3초)
  - full 동기화 후 재시작 완료 확인: 5초 간격으로 최대 180초 동안 200이 올 때까지 대기(`map.py:1586-1594`)
- `robot.charge_contact.pose_2d`는 문서에만 언급되고 코드에서는 쓰지 않습니다.
- `GET /device/wifi_info`: `active_access_point.strength` 또는 `strength`(0~100)를 신호 표시용으로 읽습니다(`:107-116`). [권장]
- 로봇을 수동 등록(`POST /api/robots`)하면 `/device/info` 없이도 배차는 동작합니다.

### F-3. 비상정지 — `GET /chassis/status` [필수: 태블릿 배너]
- `estop_monitor`가 로봇마다 3초 주기, 타임아웃 4초로 조회합니다(`services/estop_monitor.py:38-41, 87-111`).
- 상태가 200이어야 하고, `emergency_stop_pressed`(bool)를 읽습니다. 4회 연속 실패하면 "모름(None)"으로 바꿉니다.
- 사용처는 태블릿 배너뿐입니다(`routers/dispatch.py:438-452`). 배차를 막는 조건은 아닙니다.
- quick-status는 같은 응답에서 `control_mode`(`"remote"`면 REMOTE)도 읽습니다(`robot.py:57-61`).

### F-4. `GET` / `POST /robot-params` [필수: 속도 제어. 안전존이 이 경로로 정지시킴]
- POST 본문은 **부분 dict**이고 키는 파라미터 경로 문자열입니다. 대표 예: `{"/wheel_control/max_forward_velocity": <float m/s>}`
  - 서버 시작 시 저장된 속도 적용(`main.py:114-133`, 3초)
  - 적재/공차 2단 속도: `jack_service.py:717-731`. 잭 동작 뒤마다 보냄.
  - 감속 정지(0.0을 약 0.15초마다 반복 전송, 최대 6초): `jack_service.py:1087-1145`. 강제 종료 시 cancel 앞에 수행.
  - 안전존 서행·정지(RED=0.0) 및 3초마다 재전송: `safety_zone.py:547-565, 1072-1077`
  - 성공 기준은 `status < 400`입니다.
  - **주행 중인 move에 즉시 반영되어야 합니다.**
- 튜닝 키(`robot.py:1314-1320`): `/control/bump_tolerance`, `/control/bump_based_speed_limit/enable`, `/wheel_control/max_forward_acc`, `/wheel_control/max_forward_decel`, `/planning/auto_hold`. [관리]
- GET은 같은 키의 flat dict를 기대합니다. `/wheel_control/max_backward_velocity`와 `/wheel_control/max_angular_velocity`도 읽습니다(`robot.py:825-829, 1329-1338, 1375`).

### F-5. 바퀴 제어 모드와 /twist [권장: 실패해도 standard 이동으로 폴백]
- `POST /services/wheel_control/set_control_mode` 본문 `{"control_mode":"remote"|"auto"|"manual"}`, 성공 기준 `status < 400`(`jack_service.py:2158-2172`, `robot.py:691-704`)
- 제자리 회전(`jack_service.py:2190-2256`, 8초 상한)과 직선 이탈(`2085-2155`)
  1. remote로 전환
  2. WS로 `/twist`를 0.15초마다 반복 전송
  3. 끝나면 `0,0` 전송 후 auto로 복귀
- 한 번 실패하면 서버가 재시작될 때까지 그 로봇에서는 다시 시도하지 않습니다.

### F-6. 기타 서비스
- `POST /services/restart_service` `{}`: full 맵 동기화 후, 위치 복구 실패 시(`robot_map_service.py:173-176`, `robot.py:1032`). 문서에 적힌 `restart_py_axbot`과 이름이 다릅니다. 실제 코드는 `restart_service`입니다. [관리]
- `POST /services/baseboard/shutdown` `{"target":"main_power_supply","reboot":false}`(`robot.py:1283-1295`). [관리]
- `POST /services/setup_wifi`: `robot_api/ap_set.py`라는 **독립 스크립트에만** 있고 백엔드에서 import하지 않습니다. 구현하지 않아도 됩니다.

### F-7. 8090이 아닌 채널: 음성 [선택, 기본 꺼짐]
- `ws://{ip}:9000/`(`services/robot_voice.py`)
  - 명령 프레임: `{deviceId:<SN>, id:uuid, cmd, args, timeoutSec:15, needConfirm:true, timestamp:ms}`
  - 응답에서 `code`(0이면 접수)를 읽습니다(`:58-91`).
  - cmd 종류: `startPlayAudio{mode,url,audioId,volume,interval:-1,num:1,duration}`, `stopPlayAudio{mode}`, `setVoice{type:<0-100 볼륨>,mode}`
- 같은 소켓으로 들어오는 상태 스트림에서 `state.speed`를 읽습니다(`:244-272`).
- 설정에서 꺼져 있어도 워커가 9000 포트에 연결을 시도하고, 실패하면 5초마다 재시도 로그만 남깁니다. 동작에는 영향이 없습니다.

---

## G) WebSocket `ws://{ip}:8090/ws/v2/topics`

### 연결과 메시지 규칙
- 매번 `websocket.create_connection(url, timeout=2~15)`으로 새로 엽니다. **짧게 열고 닫는 연결이 매우 많습니다.**
  - 예외는 `/twist` 전용으로 로봇당 하나씩 유지하는 연결(`robot.py:712-736`)과 안전존 상시 연결(`safety_zone.py:855`)입니다.
- 구독은 토픽 하나당 메시지 하나입니다: `{"enable_topic":"<topic>"}`.
- `disable_topic`은 백엔드가 직접 보내지 않습니다. 프론트 릴레이(`map.py:2316-2364`)는 클라이언트가 보낸 문자열을 그대로 로봇에 전달합니다.
- 수신 메시지는 모두 최상위에 `"topic"` 키가 있고 필드가 **평탄하게** 붙어 있다고 가정합니다.
- 로봇으로 가는 명령은 `{"topic":"/twist","linear_velocity":<m/s>,"angular_velocity":<rad/s>}` 하나뿐입니다.
- **중요**: 구독 직후 **현재 값을 바로 1회 보내야** 합니다(latched 동작).
  - `read_jack_state`는 첫 패킷 이후 1.2초만 더 기다리고, 아무것도 안 오면 None을 돌려줍니다. 그러면 적재 판정 불가, 이동 거부(JackBusy)로 이어집니다(`jack_service.py:982-1028`).
  - `/tracked_pose`, `/planning_state`, `/battery_state`도 같은 패턴입니다.

### 토픽별로 읽는 필드

| 토픽 | 필수 여부 | 읽는 필드 | 쓰는 곳 |
|---|---|---|---|
| `/tracked_pose` | **필수** | `pos[0]`, `pos[1]`, `ori`(rad). 안전존은 약 1Hz 이상을 기대 | `map.py:710-723`, `safety_zone.py:895-911`, 프론트 |
| `/jack_state` | **필수** | `state`(`jacking_up`/`jacking_down`/`hold`...), `progress`(0~1 float), `weight`. 동작 중 약 1Hz | `jack_service.py:757-778, 1000-1017, 1043-1051` |
| `/planning_state` | 권장 | `move_state`(`moving`/`idle`/`succeeded`/`failed`/`cancelled`/`none`), `action_type`(`charge`), `is_waiting_for_dest`(bool). 데드락 감시는 꺼져 있지만 `remaining_distance`도 읽음 | `robot_live_service.py:70-73`, `deadlock_monitor.py:54-72` |
| `/detailed_battery_state`, `/battery_state` | 권장(배차의 배터리 조건) | `percentage`(0~1 또는 0~100), `power_supply_status`. quick-status는 `level`, `power_percent`도 폴백으로 읽음 | `robot_live_service.py:205, 219`, `robot.py:78-89` |
| `/global_positioning_state` | 권장 | `state`: `succeeded`/`success`/`done`이면 성공, `failed`/`error`이면 실패 | `jack_service.py:1195-1204` |
| `/slam/state` | 권장 | `lidar_matched` 또는 `reliable`이 truthy면 성공 | `jack_service.py:1205-1209` |
| `/robot_model` | 안전존용 | `footprint`: `[[x,y],...]`(로봇 좌표계, X=오른쪽, Y=앞), `width` | `safety_zone.py:912-923, 666-684` |
| `/scan_matched_points2` | 안전존용(기능은 기본 꺼짐, 연결은 항상 함) | `points` 또는 `data`: `[[x,y,(z)],...]` 또는 `{x,y}`. **맵 좌표계**. `stamp`(epoch 초) | `safety_zone.py:924-952, 1045`, `687-715` |
| `/detected_rack` | 관리 | `rack_detected`, `rack_box(_aligned).{width, depth\|height}` | `rack_detect_service.py:38-75` |
| `/nearby_robots` | 사용 안 함(데드락 감시 비활성, `main.py:106-108, 180-183`) | `robots` 또는 `nearby_robots` 리스트 | `deadlock_monitor.py:55, 71` |
| `/map`, `/maps/5cm/1hz`, `/maps/1cm/1hz`, `/trajectory` | 관리(맵핑 화면 릴레이) | 맵: `data`(base64 png), `size`, `origin`, `resolution`. 궤적: `points` | `robot_map_service.py:17-23`, `MappingModal.tsx:240-329` |

---

## H) 엔드투엔드 시퀀스

### H-1. 랙 작업 1건 (배송 모드 R→J, `dispatch_service._worker_loop_delivery` 3887-4084)
1. **가용 로봇 선정**(`find_available_robot` 3121-3170): 캐시가 만료됐으면 F-1 라이브 조회를 합니다. 배터리 `min_battery` 이상인 로봇 중 고릅니다.
2. **R로 접근**(`_approach_before_align` 876-981 → `_move_to_entry_poi` 1110-1233)
   - WS `/tracked_pose`로 출발점을 읽습니다.
   - 경로를 계획합니다. 경로가 있으면 출발 방향을 맞춥니다: 제자리 회전(`set_control_mode remote` → `/twist` 반복 → `auto`), 실패하면 `standard` 이동(현재 x,y, 새 ori)으로 폴백합니다.
   - `POST /chassis/moves` `along_given_route`로 `R1-1`(진입점)까지 가고, `GET /chassis/moves/{id}`를 0.2~0.5초 주기로 폴링합니다.
   - 모든 이동 POST 전에 `/jack_state` 확인이 끼어들 수 있습니다.
3. **랙 정렬**(`align_with_retry` `jack_service.py:1318-1400`): `align_with_rack`(R의 x,y,ori) 최대 4회. 1회 실패 뒤에는 `start_global_positioning`과 WS로 결과 확인, 이후 실패마다 10초 대기 후 재시도합니다. 4회 모두 실패하면 "랙 없음"으로 처리하고 다음 예약 또는 충전소로 갑니다.
4. **잭업**: `GET /chassis/moves/current`(404 또는 moving 아님 확인) → `POST /services/jack_up` → WS `/jack_state`로 progress ≥ 0.95 확인 → `POST /robot-params`(적재 속도) → 8초 대기.
5. **랙 자리 이탈**(`_escape_after_pickup` 984-1037): 포즈를 읽고 `standard`로 `R1-1`까지, 방향은 현재 ori 그대로.
6. **J로 이동**(`_move_to_jack_point` 3698-3732): `along_given_route`로 `J1-1`까지 → `to_unload_point`로 J(x,y,ori), 최대 8회, 각 120초.
7. **하차**(`_dropoff_at_poi` 3734-3777): `POST /services/jack_down` → `/jack_state` progress ≤ 0.05 확인 → `POST /robot-params`(공차 속도) → 8초 대기 → 포즈 읽기 → `standard`로 현재 heading 방향 `RACK_ESCAPE_M` 앞까지 전진.
8. **다음 예약이 있으면 2번으로 돌아가고, 없으면 H-2로 갑니다.**

### H-2. 충전 복귀 (`_park_at_charger` 3780-3884)
1. `along_given_route`로 `C1-1`까지 이동합니다(60초+). 이동 중에는 예약을 감시하고, 예약이 생기면 서버 쪽 플래그로 이동을 중단합니다.
2. 2초 대기 후 `POST /chassis/moves` `{type:"charge", target_x/y/ori: C1, charge_retry_count:5}`를 보내고 `state=="succeeded"`가 될 때까지 폴링합니다.
3. 도킹 중에는 끊지 않습니다. 충전 여부는 이후 라이브 조회의 battery `power_supply_status`로 화면에만 표시합니다.

### H-3. 부팅 복구 (`services/boot_recovery.py`)
1. 10초마다 `online_ips_cached`로 온라인 여부를 봅니다(`:95-144`). **offline에서 online으로 바뀐 것**이 관측되고 활성 워커가 없을 때만 복구합니다.
2. 8초 대기 → `GET /chassis/current-map` → DB의 `robot_map_id`와 다르면 `POST /chassis/current-map {"map_id"}` 후 2초 대기(`:174-196`).
3. `POST /chassis/pose`로 충전소 POI 좌표와 ori를 주입합니다. 로봇이 항상 도킹 상태로 부팅한다는 전제입니다(`:228-306`).
4. WS `/jack_state`로 적재 플래그를 보정합니다(`:205-220`). 서버가 막 시작했을 때도 같은 보정을 한 번 합니다(`:45-88`).

추가로 **서버 재시작 시 세션 복구**(`dispatch_service.recover_on_startup` 2895-3115)는 `PATCH /chassis/moves/current {"state":"cancelled"}`(5초), `/jack_state`(5초), `/tracked_pose`(5초)를 사용합니다. 포즈에서 1.5m 이내의 J POI를 도착지로 확정합니다.

---

## 요약: 최소 구현 목록
- **REST [필수]**
  - `POST /chassis/moves` (`standard`, `along_given_route`, `align_with_rack`, `to_unload_point`, `charge`)
  - `GET /chassis/moves/{id}`
  - `GET /chassis/moves/current` (이동 없으면 404)
  - `PATCH /chassis/moves/current`
  - `POST /services/jack_up`, `POST /services/jack_down` (JSON 응답)
  - `GET` / `POST /chassis/current-map` (POST는 200)
  - `POST /chassis/pose`
  - `GET /chassis/status`
  - `GET` / `POST /robot-params`
  - `GET /device/info` (자동 등록 시)
  - `GET` / `PATCH /system/settings/user`
  - `GET /maps`, `GET /maps/{id}` (`overlays`는 문자열), `PATCH /maps/{id}`, `GET /maps/{id}.png`
- **WS [필수]**: `/tracked_pose`, `/jack_state` (구독 즉시 현재 값 전송)
- **[권장]**: `/planning_state`, 배터리 토픽 2종, `/global_positioning_state`, `/slam/state`, `/services/start_global_positioning`, `/services/wheel_control/set_control_mode`와 WS `/twist`, `/device/wifi_info`
- **[관리]**: `/mappings*`, 맵 POST/PUT/DELETE, `/services/restart_service`, `/services/baseboard/shutdown`, 랙 감지, 안전존 토픽(`/robot_model`, `/scan_matched_points2`), 9000 포트 음성
- **AutoXing 클라우드(`autoxing_api/`)**는 위 흐름 어디에도 필요하지 않습니다.
- **코드와 문서의 차이**
  - 폴링 주기: 문서 2초, 실제 코드 0.5초
  - 재시작 API: 문서 `/services/restart_py_axbot`, 실제 코드 `/services/restart_service`
  - `scripts/`·`tools/`의 진단 스크립트는 `/alerts`, `/chassis_state` 등을 쓰지만 백엔드에서는 쓰지 않습니다.
