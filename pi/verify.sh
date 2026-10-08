#!/bin/bash
# Checks the Pi against the setup in docs/build-guide.md, section 1.
# It only looks; it changes nothing. Run it on the Pi.
set -u

section() { printf '\n=== %s ===\n' "$1"; }

section IDENTITY
hostname; hostname -f; whoami; uname -m; uname -r
grep -E 'PRETTY_NAME|VERSION_ID' /etc/os-release

section NETWORK
nmcli device status
nmcli radio wifi
nmcli -f NAME,TYPE,DEVICE,AUTOCONNECT connection show
iw reg get 2>/dev/null | grep country || echo "no Wi-Fi country set"

section INTERFACES
echo "serial hw (0 = on):      $(sudo raspi-config nonint get_serial_hw)"
echo "serial console (1 = off): $(sudo raspi-config nonint get_serial_cons)"
echo "i2c (0 = on):            $(sudo raspi-config nonint get_i2c)"
ls -l /dev/serial0 /dev/i2c-1
grep -Fx 'dtoverlay=disable-bt' /boot/firmware/config.txt
id -nG | tr ' ' '\n' | grep -xE 'dialout|gpio|i2c|spi' | sort | tr '\n' ' '; echo "(log out and in if a group is missing)"

section PIGPIO
pigpiod -v
systemctl is-enabled pigpiod
systemctl is-active pigpiod

section WATCHDOG
systemctl show --property=RuntimeWatchdogUSec,RuntimeWatchdogPreUSec,RebootWatchdogUSec
ls -l /dev/watchdog*
sudo wdctl 2>/dev/null || echo "wdctl unavailable"

section SSH
sudo sshd -t && echo "sshd config ok"
sudo sshd -T | grep -E '^(passwordauthentication|kbdinteractiveauthentication|permitrootlogin) '
systemctl is-enabled ssh
systemctl is-active ssh

section AVAHI
systemctl is-enabled avahi-daemon
systemctl is-active avahi-daemon

section TIMERS
systemctl is-enabled robot-network-recovery.timer
systemctl is-active robot-network-recovery.timer
systemctl list-timers --all | grep robot-network

section FILESYSTEM
findmnt /
sudo tune2fs -l "$(findmnt -n -o SOURCE /)" | grep -E 'Filesystem state|Errors behavior|Last checked'
grep -o 'fsck.repair=[a-z]*' /proc/cmdline || echo "fsck.repair not set"

section THERMAL/POWER
vcgencmd measure_temp
vcgencmd get_throttled

section FAILED SERVICES
systemctl --failed

section PYTHON
if [ -x "$HOME/robot/.venv/bin/python" ]; then
  "$HOME/robot/.venv/bin/python" -c "import serial, gpiozero, lgpio, smbus2, pigpio, numpy; print('ALL ROBOT PYTHON PACKAGES OK')"
else
  echo "no ~/robot/.venv yet"
fi

section GIT
if [ -d "$HOME/robot/.git" ]; then
  git -C "$HOME/robot" status
  git -C "$HOME/robot" branch --show-current
else
  echo "no ~/robot checkout yet"
fi
