#!/usr/bin/env bash
# Set up a Raspberry Pi 5 (Ubuntu 24.04) as QBi: packages, PHAT boot config,
# camera (Raspberry Pi's libcamera), speaker, and the boot services.
#
#   ./setup.sh             every step below, in order (asks for sudo)
#   ./setup.sh check       report what is and is not set up; changes nothing
#   ./setup.sh <step>...   only those steps
#
# Steps: packages python command boot libcamera audio services
# Run it as your normal user from the repo root; it uses sudo where it must.
# Safe to run again: every step checks before it changes anything.
# The boot step needs a reboot to take effect.

set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG=/boot/firmware/config.txt
CMDLINE=/boot/firmware/cmdline.txt
LIBCAMERA_TAG="v0.8.0+rpt20261104"
LIBCAMERA_PREFIX="$HOME/.local/libcamera"
LIBCAMERA_SRC="$HOME/third_party/libcamera"
BEGIN="# >>> QBi (managed by QBi_core/setup.sh) >>>"
END="# <<< QBi <<<"

say()  { printf '\n\033[1m== %s\033[0m\n' "$*"; }
ok()   { printf '  \033[32mok\033[0m   %s\n' "$*"; }
todo() { printf '  \033[33mtodo\033[0m %s\n' "$*"; }

# -- packages ----------------------------------------------------------------
APT_PACKAGES=(
  # robot runtime
  python3-numpy python3-opencv python3-yaml python3-serial python3-lgpio
  python3-pytest mpg123 alsa-utils i2c-tools gpiod
  # phone / Mac app: its WebSocket, and Bonjour so the app finds the robot
  python3-websockets avahi-daemon
  # camera: GStreamer, used by OpenCV to read libcamerasrc
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good
  # libcamera build
  git meson ninja-build g++ pkg-config libyaml-dev python3-jinja2 python3-ply
  libgnutls28-dev libdw-dev libunwind-dev libudev-dev
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev
)

step_packages() {
  say "apt packages"
  local missing=()
  for p in "${APT_PACKAGES[@]}"; do
    dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p")
  done
  if ((${#missing[@]})); then
    sudo apt-get update
    sudo apt-get install -y "${missing[@]}"
  fi
  ok "all ${#APT_PACKAGES[@]} packages installed"
  # serial bus and GPIO chip are group dialout; I2C is group i2c (dialout does
  # NOT grant I2C on this image); audio for the speaker
  for g in dialout i2c audio video; do
    if id -nG "$USER" | tr ' ' '\n' | grep -qx "$g"; then ok "in group $g"
    else sudo usermod -aG "$g" "$USER"; todo "added to group $g (log out and in)"; fi
  done
}

# -- python ------------------------------------------------------------------
# torch and ultralytics go to ~/.local ON TOP of apt's numpy 1.26 and OpenCV
# 4.6 -- the only OpenCV build here with GStreamer. pip must not replace them:
#  * torch from the CPU index (the default pulls ~1 GB of CUDA wheels)
#  * ultralytics pulls opencv-python (no GStreamer) and numpy 2 -> removed after
step_python() {
  say "python packages (torch CPU, ultralytics)"
  local pip=(python3 -m pip install --user --break-system-packages)
  python3 -c "import torch" 2>/dev/null \
    || "${pip[@]}" torch torchvision --index-url https://download.pytorch.org/whl/cpu
  python3 -c "import ultralytics" 2>/dev/null || "${pip[@]}" ultralytics
  python3 -m pip uninstall -y --break-system-packages opencv-python opencv-python-headless 2>/dev/null || true
  if python3 -c "import numpy; assert numpy.__version__.startswith('1.')" 2>/dev/null; then :
  else python3 -m pip uninstall -y --break-system-packages numpy || true; fi
  step_yolo
  check_python
}

# YOLOv8-nano weights: Ultralytics' own release (AGPL-3.0), so not kept in git.
YOLO_URL=https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt
YOLO_SHA256=f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36
step_yolo() {
  local f="$REPO/models/yolov8n.pt"
  [ -f "$f" ] && return
  mkdir -p "$REPO/models"
  if curl -fsSL -o "$f.part" "$YOLO_URL" \
     && [ "$(sha256sum "$f.part" | cut -d' ' -f1)" = "$YOLO_SHA256" ]; then
    mv "$f.part" "$f"; ok "downloaded models/yolov8n.pt"
  else
    rm -f "$f.part"; todo "could not download $YOLO_URL into models/"
  fi
}

check_python() {
  python3 - <<'EOF'
import cv2, numpy
gst = any("GStreamer" in l and "YES" in l for l in cv2.getBuildInformation().splitlines())
print(f"  {'ok  ' if gst and numpy.__version__.startswith('1.') else 'BAD '} "
      f"OpenCV {cv2.__version__} (GStreamer {'YES' if gst else 'NO'}), numpy {numpy.__version__}")
for mod in ("torch", "ultralytics"):
    try:
        m = __import__(mod); print(f"  ok   {mod} {m.__version__}")
    except ImportError:
        print(f"  todo {mod} not installed")
EOF
  if [ -f "$REPO/models/yolov8n.pt" ]; then ok "models/yolov8n.pt"
  else todo "models/yolov8n.pt missing (./setup.sh downloads it)"; fi
}

# -- the qbi command ------------------------------------------------------------
# Editable install: `qbi_bark` runs this checkout, so a git pull or a params
# edit applies without reinstalling. --no-deps: never let pip touch numpy/OpenCV.
step_command() {
  say "qbi commands"
  (cd "$REPO" && python3 -m pip install --user --no-deps --no-build-isolation \
     --break-system-packages -q -e .)
  check_command
}

check_command() {
  if command -v qbi_bark >/dev/null; then ok "qbi commands ($(dirname "$(command -v qbi_bark)"); \`qbi\` lists them)"
  elif [ -x "$HOME/.local/bin/qbi_bark" ]; then todo "qbi commands installed but ~/.local/bin is not on PATH: log out and back in"
  else todo "qbi commands not installed (./setup.sh command)"; fi
}

# -- boot config (PHAT, camera, eyes) -------------------------------------------
BOOT_BLOCK="$BEGIN
[all]
# Base-board settings first: a dtparam= after a dtoverlay= applies to that
# overlay, not to the board. The empty dtoverlay= returns to the base.
dtoverlay=
# main I2C (INA226 battery monitor, IMU) at 400 kHz
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=400000
# camera on either connector: an overlay per port; the empty one finds no
# sensor and stays unused (camera_auto_detect alone does not load it here)
camera_auto_detect=1
dtoverlay=imx708,cam0
dtoverlay=imx708,cam1
# servo bus: UART0 on GPIO14/15 -> /dev/ttyAMA0. No ,ctsrts: GPIO17 is BUS_DIR.
dtoverlay=uart0-pi5
# lidar header J9: UART4 on GPIO12/13 -> /dev/ttyAMA4
dtoverlay=uart4-pi5
# GPIO27 goes high at shutdown -> the PHAT cuts power
dtoverlay=gpio-poweroff,gpiopin=27
# eyes: left on GPIO0/1 -> i2c-0, right on GPIO6/7 -> i2c-3
dtoverlay=i2c0-pi5,baudrate=400000
dtoverlay=i2c3-pi5,baudrate=400000
# button LED (GPIO23) on from boot
gpio=23=op,dh
usb_max_current_enable=1
$END"

step_boot() {
  say "boot config ($CONFIG, $CMDLINE)"
  [ -f "$CONFIG.pre-qbi" ] || sudo cp "$CONFIG" "$CONFIG.pre-qbi"
  [ -f "$CMDLINE.pre-qbi" ] || sudo cp "$CMDLINE" "$CMDLINE.pre-qbi"
  local tmp; tmp=$(mktemp)
  # replace our block if present, else append it
  # Drop our old block, and any line elsewhere that repeats one of its
  # settings (a hand-added copy), so nothing is set twice.
  printf '%s\n' "$BOOT_BLOCK" | grep -v '^#\|^\[\|^$' > "$tmp.ours"
  sudo awk -v b="$BEGIN" -v e="$END" '
    NR==FNR {ours[$0]=1; next}
    $0==b {skip=1} !skip && !($0 in ours) {print} $0==e {skip=0}
  ' "$tmp.ours" "$CONFIG" > "$tmp"
  rm -f "$tmp.ours"
  printf '\n%s\n' "$BOOT_BLOCK" >> "$tmp"
  # SPI0 CE1 is GPIO7, the right eye's SCL: SPI must be off
  sed -i 's/^dtparam=spi=on/#dtparam=spi=on  # off for QBi: GPIO7 is the right eye/' "$tmp"
  # camera_auto_detect=0 elsewhere would override ours
  sed -i -e 's/^camera_auto_detect=0/#&  # QBi: set below/' "$tmp"
  if ! sudo cmp -s "$tmp" "$CONFIG"; then sudo cp "$tmp" "$CONFIG"; todo "config.txt updated (reboot)"
  else ok "config.txt has the QBi block"; fi
  rm -f "$tmp"
  # /dev/ttyAMA0 is the servo bus: no serial console on it
  if grep -q "console=serial0" "$CMDLINE"; then
    sudo sed -i 's/console=serial0,[0-9]* *//' "$CMDLINE"; todo "serial console removed (reboot)"
  else ok "no serial console in cmdline.txt"; fi
  sudo systemctl disable --now serial-getty@ttyAMA0.service >/dev/null 2>&1 || true
  ok "serial-getty@ttyAMA0 disabled"
  # 5 A supply from the PHAT: lets the Pi give the USB ports full current
  if command -v rpi-eeprom-config >/dev/null; then
    if sudo rpi-eeprom-config 2>/dev/null | grep -q "^PSU_MAX_CURRENT=5000"; then ok "EEPROM PSU_MAX_CURRENT=5000"
    else todo "set PSU_MAX_CURRENT=5000: sudo -E rpi-eeprom-config --edit"; fi
  fi
}

# -- libcamera -----------------------------------------------------------------
# Ubuntu's libcamera 0.2 cannot drive a Pi 5 camera. Raspberry Pi's fork is
# only packaged for Raspberry Pi OS, so it is built here (~10 min on 3 cores):
# the PiSP pipeline and the GStreamer plugin only, into ~/.local/libcamera.
# qbi.demos.bark loads it by itself; other tools need:  source ~/.local/libcamera/env.sh
step_libcamera() {
  say "libcamera $LIBCAMERA_TAG"
  if [ -f "$LIBCAMERA_PREFIX/env.sh" ]; then ok "installed in $LIBCAMERA_PREFIX"; return; fi
  mkdir -p "$(dirname "$LIBCAMERA_SRC")"
  [ -d "$LIBCAMERA_SRC" ] || git clone --depth 1 --branch "$LIBCAMERA_TAG" \
      https://github.com/raspberrypi/libcamera.git "$LIBCAMERA_SRC"
  (cd "$LIBCAMERA_SRC" &&
   meson setup build --wipe --buildtype=release --prefix="$LIBCAMERA_PREFIX" \
     -Dpipelines=rpi/pisp -Dipas=rpi/pisp -Dgstreamer=enabled -Dv4l2=false \
     -Dcam=disabled -Dqcam=disabled -Dlc-compliance=disabled -Dtest=false \
     -Ddocumentation=disabled -Dpycamera=disabled &&
   nice -n 10 ninja -C build -j3 &&
   ninja -C build install)
  local lib gst
  lib=$(dirname "$(find "$LIBCAMERA_PREFIX" -name 'libcamera.so*' | head -1)")
  gst=$(dirname "$(find "$LIBCAMERA_PREFIX" -name 'libgstlibcamera.so' | head -1)")
  cat > "$LIBCAMERA_PREFIX/env.sh" <<EOF
# Raspberry Pi libcamera, built by QBi_core/setup.sh
export LD_LIBRARY_PATH=$lib\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}
export GST_PLUGIN_PATH=$gst\${GST_PLUGIN_PATH:+:\$GST_PLUGIN_PATH}
EOF
  rm -rf "$HOME/.cache/gstreamer-1.0"
  ok "built and installed"
}

# Which connector the camera's driver started on. On the Pi 5, CAM1 is
# RP1's I2C controller at ...80000, CAM0 at ...88000. A sensor address on
# the bus is not enough: only a bound driver gives the camera to libcamera.
check_camera_port() {
  local dev path port found=0
  for dev in /sys/bus/i2c/drivers/imx*/[0-9]*-*; do
    [ -e "$dev" ] || continue
    path=$(readlink -f "$dev")
    case "$path" in
      *80000.i2c*) port=CAM1 ;;
      *88000.i2c*) port=CAM0 ;;
      *) port="unknown connector" ;;
    esac
    ok "camera $(basename "$(dirname "$dev")") on $port"
    found=1
  done
  ((found)) || todo "no camera driver started (ribbon cable? boot config + reboot)"
}

check_libcamera() {
  if [ ! -f "$LIBCAMERA_PREFIX/env.sh" ]; then todo "libcamera not built (./setup.sh libcamera)"; return; fi
  # shellcheck disable=SC1091
  if (source "$LIBCAMERA_PREFIX/env.sh" && gst-inspect-1.0 libcamerasrc >/dev/null 2>&1); then
    ok "libcamerasrc available ($LIBCAMERA_PREFIX)"
  else todo "libcamera built but libcamerasrc does not load"; fi
}

# -- audio ---------------------------------------------------------------------
step_audio() {
  say "USB speaker volume"
  local card
  card=$(awk -F'[][]' '/USB-Audio|USB Audio|UACDemo/ {gsub(/ /,"",$2); print $2; exit}' /proc/asound/cards)
  if [ -z "$card" ]; then todo "no USB speaker found in /proc/asound/cards"; return; fi
  for ctl in Speaker PCM; do amixer -c "$card" -q sset "$ctl" 100% unmute 2>/dev/null || true; done
  # the mic loopback feeds the mic into the speaker (squeal): off
  amixer -c "$card" -q cset name='Mic Playback Switch' off 2>/dev/null || true
  sudo alsactl store >/dev/null 2>&1 || true
  ok "card $card at full volume (saved)"
}

# -- services -------------------------------------------------------------------
EYES_UNIT=/etc/systemd/system/qbi-eyes.service

step_services() {
  say "services"
  # runstop: root daemon owning the PHAT button and LED. Without it every
  # servo write that could move the robot is refused (QBI_NO_RUNSTOP=1 bypasses).
  (cd "$REPO" && sudo python3 -m qbi.runstop.daemon --install)
  ok "qbi-runstop installed and started"
  # eyes: the one process that owns both OLEDs, as the normal user (group i2c)
  sudo tee "$EYES_UNIT" >/dev/null <<EOF
[Unit]
Description=QBi eyes (both OLED panels)
After=multi-user.target

[Service]
Type=simple
User=$USER
WorkingDirectory=$REPO
ExecStart=/usr/bin/python3 -u -m qbi.eyes.run
Restart=always
RestartSec=2
Nice=10

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload
  sudo systemctl enable --now qbi-eyes.service
  ok "qbi-eyes installed and started"
  # app server: the phone / Mac app's end, as the normal user; it starts the
  # walking and hunt programs itself. Also writes the avahi (Bonjour) file.
  (cd "$REPO" && sudo python3 -m qbi.app.server --install)
  ok "qbi-app-server installed and started"
}

# -- check ---------------------------------------------------------------------
check() {
  say "packages"
  local n=0; for p in "${APT_PACKAGES[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || { todo "apt: $p"; n=$((n+1)); }; done
  ((n)) || ok "all apt packages"
  for g in dialout i2c audio; do id -nG "$USER" | tr ' ' '\n' | grep -qx "$g" && ok "group $g" || todo "group $g"; done
  say "python"; check_python
  say "qbi commands"; check_command
  say "boot"
  local missing=0 line
  while IFS= read -r line; do
    grep -qxF -- "$line" "$CONFIG" || { todo "config.txt lacks: $line"; missing=1; }
  done < <(printf '%s\n' "$BOOT_BLOCK" | grep -v '^#\|^\[\|^$\|^dtoverlay=$')
  ((missing)) || ok "config.txt has every QBi setting"
  grep -q "console=serial0" "$CMDLINE" && todo "serial console still on ttyAMA0" || ok "no serial console"
  say "devices"
  for d in /dev/ttyAMA0 /dev/ttyAMA4 /dev/i2c-0 /dev/i2c-1 /dev/i2c-3 /dev/gpiochip4; do
    [ -e "$d" ] && ok "$d" || todo "$d missing (boot config + reboot)"; done
  # capture first: grep -q exits early, and under pipefail that reads as a failure
  local scan
  for b in 0 3; do
    scan=$(i2cdetect -y "$b" 2>/dev/null || true)
    [[ "$scan" == *" 3c"* ]] && ok "eye panel on i2c-$b" || todo "no eye panel on i2c-$b"
  done
  scan=$(i2cdetect -y 1 2>/dev/null || true)
  [[ "$scan" == *" 40"* ]] && ok "INA226 battery monitor (i2c-1 0x40)" || todo "no INA226 on i2c-1"
  say "camera"; check_camera_port; check_libcamera
  say "audio"
  grep -qE "USB-Audio|USB Audio|UACDemo" /proc/asound/cards && ok "USB speaker present" || todo "no USB speaker"
  say "services"
  for s in qbi-runstop qbi-eyes qbi-app-server; do
    if systemctl is-active --quiet "$s"; then ok "$s running"
    elif systemctl is-enabled --quiet "$s" 2>/dev/null; then todo "$s enabled but not running"
    else todo "$s not installed (./setup.sh services)"; fi
  done
  [ -f /etc/avahi/services/qbi.service ] && ok "app advertised over Bonjour (avahi)" \
    || todo "no /etc/avahi/services/qbi.service (./setup.sh services)"
  systemctl is-active --quiet avahi-daemon && ok "avahi-daemon running" || todo "avahi-daemon not running"
  local unit; unit=$(systemctl cat qbi-runstop 2>/dev/null || true)
  if grep -qE '^(After|Wants)=.*dev-gpiochip4\.device' <<<"$unit"; then
    todo "qbi-runstop waits 90 s at boot on dev-gpiochip4.device: re-run ./setup.sh services"; fi
}

main() {
  cd "$REPO"
  if [ $# -eq 0 ]; then set -- packages python command boot libcamera audio services; fi
  for s in "$@"; do
    case "$s" in
      check) check ;;
      packages|python|command|boot|libcamera|audio|services) "step_$s" ;;
      *) echo "unknown step: $s (packages python command boot libcamera audio services check)"; exit 2 ;;
    esac
  done
  if [[ " $* " == *" boot "* ]]; then echo; echo "Reboot for the boot config to take effect."; fi
}

main "$@"
