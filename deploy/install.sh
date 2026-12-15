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
sudo apt install -y hailo-all python3-picamera2 python3-opencv python3-numpy \
  python3-gpiozero python3-venv libportaudio2 espeak-ng i2c-tools

echo "== I2C (tilt sensor) and two UARTs (ultrasonic, radar)"
add_line() { grep -qxF "$1" "$CONFIG" || echo "$1" | sudo tee -a "$CONFIG" >/dev/null; }
add_line "dtparam=i2c_arm=on"
add_line "dtparam=uart0=on"
add_line "dtoverlay=uart2-pi5"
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
echo "  $VENV/bin/python tools/check_hardware.py all"
echo "SoundVision starts by itself at boot. Logs: journalctl -u soundvision -f"
