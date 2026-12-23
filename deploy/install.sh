#!/usr/bin/env bash
# One-time setup on the Raspberry Pi 5 (Raspberry Pi OS 64-bit Lite).
# Run from the soundvision repo folder:   bash deploy/install.sh
set -euo pipefail

DIR="$(cd "$(dirname "$0")/.." && pwd)"
VENV="$HOME/soundvision-venv"
USER_NAME="$(id -un)"
CONFIG=/boot/firmware/config.txt

echo "== System packages"
sudo apt update
sudo apt full-upgrade -y
# On Raspberry Pi OS Trixie the Hailo driver is built with DKMS, so dkms must be
# installed before hailo-all or the AI HAT+ driver doesn't get built.
sudo apt install -y dkms
sudo apt install -y hailo-all python3-picamera2 python3-opencv python3-numpy \
  python3-gpiozero python3-venv libportaudio2 espeak-ng i2c-tools

echo "== Compressed memory (zram), so the 1 GB Pi has room to spare"
if swapon --show=NAME --noheadings 2>/dev/null | grep -q zram; then
  echo "  zram already on"
else
  sudo apt install -y zram-tools
  # Up to half the RAM as compressed swap, used before any swap file on the SD card.
  printf 'ALGO=zstd\nPERCENT=50\nPRIORITY=100\n' | sudo tee /etc/default/zramswap >/dev/null
  sudo systemctl enable zramswap
  sudo systemctl restart zramswap || echo "  zram starts after the reboot"
fi

echo "== I2C (tilt sensor) and two UARTs (ultrasonic, radar)"
add_line() { grep -qxF "$1" "$CONFIG" || echo "$1" | sudo tee -a "$CONFIG" >/dev/null; }
add_line "dtparam=i2c_arm=on"
add_line "dtparam=uart0=on"            # /dev/ttyAMA0 on GPIO 14/15 (ultrasonic)
add_line "dtoverlay=uart2-pi5"         # /dev/ttyAMA2 on GPIO 4/5 (radar)
# /dev/i2c-1 only exists once the i2c-dev module is loaded: load it at every
# boot, and now.
echo "i2c-dev" | sudo tee /etc/modules-load.d/i2c-dev.conf >/dev/null
sudo modprobe i2c-dev || echo "  i2c-dev loads after the reboot"
# No serial console (login prompt or boot messages) on the sensors' pins. On
# the Pi 5 the console belongs on the debug connector (ttyAMA10), not on
# uart0 (GPIO 14/15) or uart2 (GPIO 4/5).
sudo sed -i '/^dtparam=uart0_console/d' "$CONFIG"
CMDLINE=/boot/firmware/cmdline.txt
if [ -f "$CMDLINE" ] && grep -qE 'console=ttyAMA[02]([, ]|$)' "$CMDLINE"; then
  sudo sed -i -E 's/ ?console=ttyAMA[02](,[0-9]+)?//g' "$CMDLINE"
  echo "  removed a serial console on the sensors' UART from $CMDLINE"
fi
for tty in ttyAMA0 ttyAMA2; do
  sudo systemctl disable --now "serial-getty@$tty.service" >/dev/null 2>&1 || true
done
sudo usermod -aG audio,video,gpio,i2c,dialout "$USER_NAME"

echo "== Python environment"
python3 -m venv --system-site-packages "$VENV"
"$VENV/bin/pip" install --upgrade pip
"$VENV/bin/pip" install -r "$DIR/requirements-pi.txt"

echo "== Voice"
mkdir -p "$DIR/voices" "$DIR/models"
VOICE=en_US-amy-medium
BASE=https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/amy/medium
if [ ! -f "$DIR/voices/$VOICE.onnx" ]; then
  wget -q -O "$DIR/voices/$VOICE.onnx" "$BASE/$VOICE.onnx" || echo "  voice download failed; espeak-ng will be used"
  wget -q -O "$DIR/voices/$VOICE.onnx.json" "$BASE/$VOICE.onnx.json" || true
fi

echo "== Depth model (only used when depth.mode is \"hailo\")"
# Compiled for the Hailo-8L chip on the 13 TOPS AI HAT+. A 26 TOPS board can
# use it too; the AI HAT+ 2 (Hailo-10H) cannot.
DEPTH_URL=https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v2.14.0/hailo8l/scdepthv3.hef
if [ ! -f "$DIR/models/scdepthv3.hef" ]; then
  if wget -q -O "$DIR/models/scdepthv3.hef.part" "$DEPTH_URL"; then
    mv "$DIR/models/scdepthv3.hef.part" "$DIR/models/scdepthv3.hef"
  else
    rm -f "$DIR/models/scdepthv3.hef.part"
    echo "  depth model download failed; geometry mode (the default) still works"
  fi
fi

echo "== Shutdown permission for the mode button"
echo "$USER_NAME ALL=(root) NOPASSWD: /usr/sbin/shutdown, /sbin/shutdown" | \
  sudo tee /etc/sudoers.d/soundvision >/dev/null
sudo chmod 440 /etc/sudoers.d/soundvision

echo "== Service (starts at boot)"
sed -e "s#__USER__#$USER_NAME#" -e "s#__DIR__#$DIR#" -e "s#__VENV__#$VENV#" \
  "$DIR/deploy/soundvision.service" | sudo tee /etc/systemd/system/soundvision.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable soundvision

ls /usr/share/hailo-models/ 2>/dev/null || echo "  /usr/share/hailo-models not found - see README, Models"

echo
echo "Done. Reboot, then test each part with:"
echo "  $VENV/bin/python tools/check_hardware.py system   (I2C and UART device files)"
echo "  $VENV/bin/python tools/check_hardware.py all"
echo "SoundVision starts by itself at boot. Logs: journalctl -u soundvision -f"
