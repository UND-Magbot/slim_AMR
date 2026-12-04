#!/bin/bash
# 로봇 모니터(1024x600)에 안내 화면(/display)을 전체 화면으로 띄운다 (2026-12-04).
# 로그인 때 deploy/autostart/und-amr-display.desktop 이 부른다. api_node(8090)가 뜰 때까지 기다린다.
# 나가기: 화면 왼쪽 위 구석을 3초 안에 5번 → 기존 웹 화면(/), 키보드면 Alt+F4.
URL="${1:-http://127.0.0.1:8090/display}"
PROFILE="$HOME/snap/firefox/common/amr_display"     # 평소 Firefox 와 따로 (snap 은 홈 아래만 씀)
mkdir -p "$PROFILE"
# 화면 잠금 · 꺼짐 끔 (deploy/README.md 와 같음, 이미 꺼져 있으면 그대로)
gsettings set org.gnome.desktop.session idle-delay 0 2>/dev/null
gsettings set org.gnome.desktop.screensaver lock-enabled false 2>/dev/null
for i in $(seq 1 180); do
  curl -s -o /dev/null --max-time 2 "${URL%/display}/display/status" && break
  sleep 2
done
# 지난번에 비정상 종료돼도 '복구' 창이 뜨지 않게
cat > "$PROFILE/user.js" <<'JS'
user_pref("browser.sessionstore.resume_from_crash", false);
user_pref("browser.shell.checkDefaultBrowser", false);
user_pref("browser.startup.homepage_override.mstone", "ignore");
user_pref("datareporting.policy.dataSubmissionPolicyBypassNotification", true);
user_pref("toolkit.telemetry.reportingpolicy.firstRun", false);
user_pref("browser.aboutwelcome.enabled", false);
JS
exec firefox --kiosk --no-remote --profile "$PROFILE" "$URL"
