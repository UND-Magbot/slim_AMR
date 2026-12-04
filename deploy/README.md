# 배포 설정 정본

새 PC 에 설치할 때:

```bash
ln -s ~/projects/UND_AMR/ros2/und_amr_bringup ~/ros2_ws/src/und_amr_bringup   # ROS 패키지 링크
sudo cp systemd/und-amr.service systemd/und-amr-nav2.service /etc/systemd/system/
sudo cp sysctl/60-ros-udp.conf /etc/sysctl.d/ && sudo sysctl --system
sudo mkdir -p /etc/systemd/logind.conf.d && sudo cp logind/50-und-amr-keep-ipc.conf /etc/systemd/logind.conf.d/
sudo systemctl daemon-reload && sudo systemctl enable und-amr.service und-amr-nav2.service
```

- `60-ros-udp.conf` (UDP 수신 버퍼 8MB)는 빼면 안 된다. 기본값(208KB)이면 api_node 가 카메라 영상 때문에 UDP 를 버리고 TF 가 멎어 출발 중 멈춘다(2026-11-23).
- `50-und-amr-keep-ipc.conf` (RemoveIPC=no)도 빼면 안 된다. 없으면 데스크톱 로그아웃 순간 /dev/shm 이 지워져 노드 사이 데이터가 전부 멎는다(로봇이 지도에서 사라짐, 2026-11-25). logind 는 재부팅 뒤부터 적용된다.
- 라이다 2대는 같은 IP(192.168.158.98)라 랜 포트(eno1, enp2s0)로 구분한다. nmcli 연결 `lidar2`(eno1)는 `ipv4.route-metric 200`.
- 사용자 계정은 `dialout`(시리얼), `audio`(AUX 스피커) 그룹이 필요하다.
- 로그인 화면(gdm)의 pulseaudio 가 AUX(카드 1 아날로그)를 잡으면 로봇 계정에서 소리가 안 난다("장치나 자원이 동작 중", 2026-12-03). 막는 법:
  ```bash
  sudo mkdir -p /var/lib/gdm3/.config/systemd/user /var/lib/gdm3/.config/pulse
  sudo ln -sf /dev/null /var/lib/gdm3/.config/systemd/user/pulseaudio.service
  sudo ln -sf /dev/null /var/lib/gdm3/.config/systemd/user/pulseaudio.socket
  echo "autospawn = no" | sudo tee /var/lib/gdm3/.config/pulse/client.conf
  # 확인: aplay -D plughw:1,0 /usr/share/sounds/alsa/Front_Center.wav
  ```
- 터치 모니터(TYT "HDMI", 1024x600)가 리눅스에서 **초록빛으로 깨질 때**(2026-12-03): 모니터가 YCbCr 지원을 알리는데 실제로는 못 받고, amdgpu 는 HDMI 에서 YCbCr 4:4:4 를 우선한다. YCbCr 표시를 끈 EDID 로 RGB 를 강제한다(원본은 `edid/tyt-hdmi-orig.bin`).
  ```bash
  sudo mkdir -p /lib/firmware/edid && sudo cp edid/tyt-hdmi-rgb.bin /lib/firmware/edid/
  sudo cp edid/initramfs-hook-edid /etc/initramfs-tools/hooks/edid && sudo update-initramfs -u
  sudo sed -i 's|^GRUB_CMDLINE_LINUX_DEFAULT="quiet splash"|GRUB_CMDLINE_LINUX_DEFAULT="quiet splash drm.edid_firmware=HDMI-A-1:edid/tyt-hdmi-rgb.bin"|' /etc/default/grub && sudo update-grub
  sudo reboot
  ```
  되돌리기: /etc/default/grub 에서 `drm.edid_firmware=...` 를 지우고 `sudo update-grub`.
- 원격 화면(RDP, 2026-12-04): 우분투 22.04 기본 원격 데스크톱은 **로그인돼 있고 잠기지 않은 화면**만 공유한다
  (잠겨 있으면 접속 직후 끊김, 로그 "Session creation inhibited").
  ```bash
  # 자동 로그인
  sudo sed -i 's/^\[daemon\]$/[daemon]\nAutomaticLoginEnable=true\nAutomaticLogin=und_amr1/' /etc/gdm3/custom.conf
  # 화면 꺼짐 · 어둡게 · 자동 잠금 · 자동 대기 끔 (로봇 계정)
  gsettings set org.gnome.desktop.session idle-delay 0
  gsettings set org.gnome.settings-daemon.plugins.power idle-dim false
  gsettings set org.gnome.desktop.screensaver lock-enabled false
  gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type 'nothing'
  sudo systemctl mask sleep.target suspend.target hibernate.target hybrid-sleep.target
  # 원격 데스크톱: 설정 -> 공유 -> 원격 데스크톱 (원격 제어 켬, 이름 · 암호), 방화벽 필요 시 sudo ufw allow 3389/tcp
  ```
  자동 로그인이면 키 모음(keyring)이 잠긴 채라 RDP 암호를 못 읽을 수 있다 -> "암호 및 키"에서 로그인 키 모음 암호를 비우면 해결(보안 손해 있음).
