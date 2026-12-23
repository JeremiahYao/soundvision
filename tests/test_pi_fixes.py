"""Fixes from the first test on the Pi (docs/pi_test_fixes_progress.md)."""
import re
import subprocess
import sys
from pathlib import Path

import pytest

from soundvision.config import load_config

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))


# ---------------------------------------------------------------------------
# a) I2C and UART device files


def _pi(tmp_path, cmdline="console=tty1 root=PARTUUID=1 rootwait"):
    model = tmp_path / "model"
    model.write_text("Raspberry Pi 5 Model B Rev 1.0\x00")
    cmd = tmp_path / "cmdline"
    cmd.write_text(cmdline)
    return str(model), str(cmd)


def test_check_hardware_fails_with_the_fix_when_a_device_file_is_missing(tmp_path):
    import check_hardware as ch
    cfg = load_config(str(ROOT / "config.yaml"))
    model, cmd = _pi(tmp_path)
    have = {"/dev/ttyAMA0", "/dev/ttyAMA2"}                        # no /dev/i2c-1
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: p)
    assert not good
    fail = [line for line in lines if "FAIL" in line]
    assert len(fail) == 1 and "/dev/i2c-1" in fail[0] and "modprobe i2c-dev" in fail[0]
    assert "install.sh" in fail[0]
    have = {"/dev/i2c-1"}                                          # neither UART
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: p)
    fail = [line for line in lines if "FAIL" in line]
    assert not good and len(fail) == 2
    assert "/dev/ttyAMA0" in fail[0] and "dtparam=uart0=on" in fail[0]
    assert "/dev/ttyAMA2" in fail[1] and "dtoverlay=uart2-pi5" in fail[1]


def test_check_hardware_passes_when_everything_is_there(tmp_path):
    import check_hardware as ch
    cfg = load_config(str(ROOT / "config.yaml"))
    model, cmd = _pi(tmp_path, "console=serial0,115200 console=tty1 root=x")
    have = {"/dev/i2c-1", "/dev/ttyAMA0", "/dev/ttyAMA2"}
    # On the Pi 5, serial0 is the debug connector (ttyAMA10): not the sensors' pins.
    real = {"/dev/serial0": "/dev/ttyAMA10"}
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: real.get(p, p))
    assert good, lines
    assert all("FAIL" not in line for line in lines)


@pytest.mark.parametrize("cmdline", ["console=ttyAMA0,115200 root=x", "console=serial0,115200 root=x"])
def test_check_hardware_fails_on_a_serial_console_on_the_sensor_pins(tmp_path, cmdline):
    import check_hardware as ch
    cfg = load_config(str(ROOT / "config.yaml"))
    model, cmd = _pi(tmp_path, cmdline)
    have = {"/dev/i2c-1", "/dev/ttyAMA0", "/dev/ttyAMA2"}
    real = {"/dev/serial0": "/dev/ttyAMA0"}                        # dtparam=uart0_console
    lines, good = ch.device_lines(cfg, exists=have.__contains__, cmdline_path=cmd, model_path=model,
                                  realpath=lambda p: real.get(p, p))
    assert not good
    assert any("serial console" in line and "FAIL" in line for line in lines)


def test_check_hardware_skips_the_device_files_off_the_pi(tmp_path):
    import check_hardware as ch
    lines, good = ch.device_lines(load_config(None), model_path=str(tmp_path / "missing"))
    assert good and "n/a" in lines[0]


def test_install_loads_i2c_dev_at_every_boot_and_stays_safe_to_rerun():
    text = (ROOT / "deploy" / "install.sh").read_text()
    assert 'echo "i2c-dev" | sudo tee /etc/modules-load.d/i2c-dev.conf' in text   # overwritten, not appended
    assert "sudo modprobe i2c-dev" in text
    for line in ("dtparam=i2c_arm=on", "dtparam=uart0=on", "dtoverlay=uart2-pi5"):
        assert f'add_line "{line}"' in text                       # added only if missing
    assert subprocess.run(["bash", "-n", str(ROOT / "deploy" / "install.sh")]).returncode == 0


def test_install_removes_only_a_console_on_the_sensor_uarts(tmp_path):
    text = (ROOT / "deploy" / "install.sh").read_text()
    sed = re.search(r"sudo sed -i -E '([^']+)' \"\$CMDLINE\"", text).group(1)
    f = tmp_path / "cmdline.txt"
    f.write_text("console=serial0,115200 console=ttyAMA0,115200 console=tty1 root=PARTUUID=1 rootwait\n")
    for _ in range(2):                                            # twice: safe to run again
        subprocess.run(["sed", "-i", "-E", sed, str(f)], check=True)
    assert f.read_text() == "console=serial0,115200 console=tty1 root=PARTUUID=1 rootwait\n"
