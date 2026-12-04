"""로봇 모니터 안내 화면 (2026-12-04). GET /display — 상태는 /display/status (display_status.py).

터치 모니터 1024x600 (deploy/README.md), Firefox --kiosk 로 띄운다 (deploy/autostart).
왼쪽 위 구석을 3초 안에 5번 누르면 기존 웹 화면(/)으로 간다.
api_node 를 다시 띄워야 바뀐다 (web_ui.py 와 같음).
"""

DISPLAY_PAGE = r"""<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AMR 안내</title>
<style>
:root {
  --bg: #0f172a; --bg2: #1e293b; --fg: #ffffff; --soft: rgba(255,255,255,.78);
  --line: rgba(255,255,255,.18);
}
* { box-sizing: border-box; margin: 0; padding: 0; }
html, body { height: 100%; overflow: hidden; }
body {
  font-family: "Noto Sans CJK KR", "Noto Sans KR", "Malgun Gothic", sans-serif;
  color: var(--fg); background: var(--bg);
  background-image: radial-gradient(120% 90% at 15% 20%, var(--bg2) 0%, var(--bg) 70%);
  transition: background-color .5s;
  user-select: none; -webkit-user-select: none; cursor: none;
  display: grid; grid-template-rows: 72px 1fr 64px;
}
/* ---------- 상태별 색 ---------- */
body[data-mode=moving]      { --bg: #123a9c; --bg2: #2563eb; }
body[data-mode=to_rack],
body[data-mode=rack_enter],
body[data-mode=rack_exit],
body[data-mode=rack_out]    { --bg: #9a3412; --bg2: #ea580c; }
body[data-mode=lift_up],
body[data-mode=lift_down]   { --bg: #4c1d95; --bg2: #7c3aed; }
body[data-mode=to_charger],
body[data-mode=docking],
body[data-mode=charger_out] { --bg: #155e75; --bg2: #0891b2; }
body[data-mode=charging]    { --bg: #14532d; --bg2: #16a34a; }
body[data-mode=waiting]     { --bg: #334155; --bg2: #64748b; }
body[data-mode=idle]        { --bg: #0f172a; --bg2: #1e3a5f; }
body[data-mode=error]       { --bg: #78350f; --bg2: #d97706; }
body[data-mode=estop]       { --bg: #7f1d1d; --bg2: #dc2626; animation: alarm 1s steps(2) infinite; }
@keyframes alarm { 50% { --bg2: #7f1d1d; filter: brightness(.75); } }

/* ---------- 위 줄 ---------- */
header {
  display: flex; align-items: center; justify-content: space-between;
  padding: 0 28px; border-bottom: 1px solid var(--line);
  font-size: 26px; font-weight: 700; letter-spacing: .5px;
}
#clock { font-variant-numeric: tabular-nums; min-width: 110px; }
#carry {
  visibility: hidden; padding: 6px 18px; border-radius: 999px;
  background: rgba(255,255,255,.16); border: 2px solid rgba(255,255,255,.55); font-size: 22px;
}
#carry.on { visibility: visible; }
#bat { display: flex; align-items: center; gap: 10px; min-width: 110px; justify-content: flex-end;
       font-variant-numeric: tabular-nums; }
#bat svg { width: 46px; height: 24px; }
#bat .bolt { display: none; }
#bat.chg .bolt { display: inline; }
#bat.low #batfill { fill: #f87171; }
#conn { display: none; font-size: 18px; color: #fecaca; margin-left: 14px; }
#conn.on { display: inline; }

/* ---------- 가운데 ---------- */
main {
  display: grid; grid-template-columns: 300px 1fr; align-items: center;
  padding: 0 48px 0 36px; gap: 28px; min-height: 0;
}
#icon { width: 300px; height: 300px; }
#icon svg { width: 100%; height: 100%; overflow: visible; }
#icon g.ic { display: none; }
.txt { min-width: 0; }
#title { font-size: 92px; font-weight: 900; line-height: 1.08; letter-spacing: -1px; word-break: keep-all; }
#dest  { font-size: 54px; font-weight: 700; margin-top: 14px; line-height: 1.15; word-break: keep-all; }
#dest:empty { display: none; }
#sub   { font-size: 30px; font-weight: 500; color: var(--soft); margin-top: 18px; word-break: keep-all; }
#sub:empty { display: none; }
body.blocked #sub { color: #fde68a; font-weight: 700; }

/* ---------- 아래 줄 ---------- */
footer {
  display: flex; align-items: center; justify-content: center; gap: 14px;
  background: rgba(0,0,0,.22); font-size: 26px; font-weight: 700; letter-spacing: .5px;
}
footer:empty { background: transparent; }

/* ---------- 그림 ---------- */
.st { fill: none; stroke: #fff; stroke-width: 14; stroke-linecap: round; stroke-linejoin: round; }
.thin { stroke-width: 8; }
.fillw { fill: #fff; }
/* 이동: 화살표 셋이 흘러감 */
.flow { animation: drift 1.2s ease-in-out infinite; }
.flow path { animation: flow 1.2s linear infinite; opacity: .3; }
.flow path:nth-child(2) { animation-delay: .4s; }
.flow path:nth-child(3) { animation-delay: .8s; }
@keyframes flow  { 0%, 100% { opacity: .3; } 40% { opacity: 1; } }
@keyframes drift { 0% { transform: translateX(-12px); } 100% { transform: translateX(12px); } }
/* 진입: 렉 틀 안으로 들어감 / 나옴: 밖으로 */
.inward  { animation: inward 1.8s ease-in-out infinite; }
.outward { animation: outward 1.8s ease-in-out infinite; }
@keyframes inward  { 0% { transform: translateX(-70px); } 100% { transform: translateX(10px); } }
@keyframes outward { 0% { transform: translateX(0); } 100% { transform: translateX(90px); } }
/* 리프트 */
.up   { animation: up 1.4s ease-in-out infinite; }
.down { animation: down 1.4s ease-in-out infinite; }
@keyframes up   { 0% { transform: translateY(30px); } 100% { transform: translateY(-30px); } }
@keyframes down { 0% { transform: translateY(-30px); } 100% { transform: translateY(30px); } }
/* 충전: 칸이 차오름 */
.cell { opacity: .25; animation: cell 2.4s steps(1) infinite; }
.cell:nth-of-type(2) { animation-delay: .6s; }
.cell:nth-of-type(3) { animation-delay: 1.2s; }
@keyframes cell { 0% { opacity: .25; } 25% { opacity: 1; } 100% { opacity: 1; } }
/* 대기 · 멈춤 */
.pulse { animation: pulse 2.6s ease-in-out infinite; transform-origin: 150px 150px; }
@keyframes pulse { 0%,100% { transform: scale(.94); opacity: .8; } 50% { transform: scale(1); opacity: 1; } }
.blink { animation: blink 1s steps(2) infinite; }
@keyframes blink { 50% { opacity: .25; } }
.spin { animation: spin 2.4s linear infinite; transform-origin: 150px 150px; }
@keyframes spin { to { transform: rotate(360deg); } }
#hot { position: fixed; left: 0; top: 0; width: 90px; height: 90px; z-index: 9; }
@media (prefers-reduced-motion: reduce) { * { animation: none !important; } }
</style>
</head>
<body data-mode="idle">
<div id="hot"></div>
<header>
  <div><span id="clock">--:--</span><span id="conn">연결 중…</span></div>
  <div id="carry">렉 운반 중</div>
  <div id="bat">
    <svg viewBox="0 0 46 24" aria-hidden="true">
      <rect x="1.5" y="1.5" width="38" height="21" rx="4" fill="none" stroke="#fff" stroke-width="3"/>
      <rect x="41" y="7" width="4" height="10" rx="1.5" fill="#fff"/>
      <rect id="batfill" x="5" y="5" width="0" height="14" rx="2" fill="#fff"/>
      <path class="bolt" d="M23 3 L15 13 h6 l-3 8 l9 -11 h-6 z" fill="#facc15" stroke="#000" stroke-width="1"/>
    </svg>
    <span id="soc">--%</span>
  </div>
</header>
<main>
  <div id="icon">
    <svg viewBox="0 0 300 300" aria-hidden="true">
      <!-- 이동 -->
      <g class="ic" data-for="moving to_rack to_charger">
        <g class="flow">
          <path class="st" d="M70 90 L130 150 L70 210"/>
          <path class="st" d="M130 90 L190 150 L130 210"/>
          <path class="st" d="M190 90 L250 150 L190 210"/>
        </g>
      </g>
      <!-- 렉 진입 : 렉 틀(위 판 + 다리) 안으로 차체 -->
      <g class="ic" data-for="rack_enter">
        <path class="st" d="M60 90 H260 M80 90 V230 M240 90 V230"/>
        <g class="inward"><rect x="105" y="150" width="110" height="56" rx="12" class="st thin"/>
          <circle cx="130" cy="218" r="10" class="fillw"/><circle cx="190" cy="218" r="10" class="fillw"/></g>
      </g>
      <!-- 렉에서 나옴 · 렉 싣고 나옴 · 충전소에서 나옴 -->
      <g class="ic" data-for="rack_exit charger_out">
        <path class="st" d="M40 90 H150 M60 90 V230 M130 90 V230"/>
        <g class="outward"><rect x="70" y="150" width="110" height="56" rx="12" class="st thin"/>
          <circle cx="95" cy="218" r="10" class="fillw"/><circle cx="155" cy="218" r="10" class="fillw"/></g>
      </g>
      <g class="ic" data-for="rack_out">
        <g class="outward"><path class="st" d="M50 96 H190 M66 96 V150 M174 96 V150"/>
          <rect x="65" y="150" width="110" height="56" rx="12" class="st thin"/>
          <circle cx="90" cy="218" r="10" class="fillw"/><circle cx="150" cy="218" r="10" class="fillw"/></g>
      </g>
      <!-- 리프트 -->
      <g class="ic" data-for="lift_up">
        <path class="st" d="M60 250 H240"/>
        <g class="up"><path class="st" d="M80 150 H220"/><path class="st" d="M150 130 V60 M115 95 L150 60 L185 95"/></g>
      </g>
      <g class="ic" data-for="lift_down">
        <path class="st" d="M60 250 H240"/>
        <g class="down"><path class="st" d="M80 150 H220"/><path class="st" d="M150 60 V130 M115 95 L150 130 L185 95"/></g>
      </g>
      <!-- 충전소 도킹 : 플러그 -->
      <g class="ic" data-for="docking">
        <g class="outward" style="animation-direction:reverse">
          <path class="st" d="M60 150 H120 M120 110 V190 H170 A40 40 0 0 0 170 110 Z"/>
          <path class="st thin" d="M210 130 H250 M210 170 H250"/></g>
      </g>
      <!-- 충전 중 : 배터리 칸이 차오름 -->
      <g class="ic" data-for="charging">
        <rect x="50" y="95" width="180" height="110" rx="18" class="st"/>
        <rect x="236" y="128" width="20" height="44" rx="6" class="fillw"/>
        <rect class="cell fillw" x="70"  y="115" width="42" height="70" rx="6"/>
        <rect class="cell fillw" x="119" y="115" width="42" height="70" rx="6"/>
        <rect class="cell fillw" x="168" y="115" width="42" height="70" rx="6"/>
      </g>
      <!-- 잠시 대기 : 모래시계 -->
      <g class="ic" data-for="waiting">
        <g class="spin"><path class="st" d="M95 70 H205 M95 230 H205 M105 70 C105 130 195 130 195 150 C195 170 105 170 105 230 M195 70 C195 130 105 130 105 150 C105 170 195 170 195 230"/></g>
      </g>
      <!-- 대기 중 -->
      <g class="ic" data-for="idle">
        <g class="pulse"><circle cx="150" cy="150" r="100" class="st"/><path class="st" d="M105 152 L138 185 L200 118"/></g>
      </g>
      <!-- 비상정지 · 이상 -->
      <g class="ic" data-for="estop error">
        <g class="blink"><path class="st" d="M150 50 L265 245 H35 Z"/><path class="st" d="M150 115 V175"/>
          <circle cx="150" cy="210" r="11" class="fillw"/></g>
      </g>
    </svg>
  </div>
  <div class="txt">
    <div id="title">대기 중</div>
    <div id="dest"></div>
    <div id="sub"></div>
  </div>
</main>
<footer id="foot"></footer>
<script>
const FOOT = {
  moving: "로봇이 이동 중입니다 · 진행 방향을 비켜 주세요",
  to_rack: "로봇이 이동 중입니다 · 진행 방향을 비켜 주세요",
  to_charger: "로봇이 이동 중입니다 · 진행 방향을 비켜 주세요",
  rack_enter: "렉 주변에서 떨어져 주세요",
  rack_exit: "렉 주변에서 떨어져 주세요",
  rack_out: "렉을 싣고 움직입니다 · 주변에서 떨어져 주세요",
  lift_up: "렉 주변에서 떨어져 주세요",
  lift_down: "렉 주변에서 떨어져 주세요",
  docking: "충전소 주변에서 떨어져 주세요",
  charger_out: "로봇이 출발합니다 · 앞을 비워 주세요",
  waiting: "곧 출발합니다",
  estop: "관리자에게 알려 주세요",
  error: "관리자에게 알려 주세요",
  charging: "", idle: ""
};
const $ = id => document.getElementById(id);
let last = "", lastOk = Date.now();

function show(d) {
  const mode = d.mode || "idle";
  if (document.body.dataset.mode !== mode) document.body.dataset.mode = mode;
  document.body.classList.toggle("blocked", !!d.blocked);
  const key = [mode, d.title, d.dest, d.sub].join("|");
  if (key !== last) {
    last = key;
    $("title").textContent = d.title || "";
    $("dest").textContent = d.dest ? "→ " + d.dest : "";
    $("sub").textContent = d.sub || "";
    $("foot").textContent = FOOT[mode] || "";
    document.querySelectorAll("#icon g.ic").forEach(g => {
      g.style.display = g.dataset.for.split(" ").includes(mode) ? "inline" : "none";
    });
  }
  $("carry").classList.toggle("on", !!d.carrying);
  const soc = (typeof d.battery === "number") ? Math.max(0, Math.min(100, d.battery)) : null;
  $("soc").textContent = soc === null ? "--%" : soc + "%";
  $("batfill").setAttribute("width", soc === null ? 0 : (31 * soc / 100).toFixed(1));
  $("bat").classList.toggle("chg", !!d.charging);
  $("bat").classList.toggle("low", soc !== null && soc < 20);
}

async function poll() {
  try {
    const r = await fetch("/display/status", {cache: "no-store"});
    if (r.ok) { show(await r.json()); lastOk = Date.now(); }
  } catch (e) { /* 다음 번에 */ }
  $("conn").classList.toggle("on", Date.now() - lastOk > 3000);
}
function tick() {
  const t = new Date();
  $("clock").textContent = String(t.getHours()).padStart(2, "0") + ":" + String(t.getMinutes()).padStart(2, "0");
}
// 왼쪽 위 구석 3초 안에 5번 -> 기존 웹 화면
let taps = [];
$("hot").addEventListener("pointerdown", () => {
  const now = Date.now();
  taps = taps.filter(t => now - t < 3000); taps.push(now);
  if (taps.length >= 5) location.href = "/";
});
show({mode: "idle", title: "대기 중"});
tick(); poll();
setInterval(poll, 500); setInterval(tick, 1000);
</script>
</body>
</html>
"""
