#!/bin/bash
# Sets up the Raspberry Pi for the robot. Run it once, on the Pi. pi/install.ps1 runs it for you;
# see docs/build-guide.md, section 1.
# It asks for the name of your normal Wi-Fi network, and for a password for the Robot-Fallback hotspot.
# Nothing here can make the robot move: it installs no program that starts by itself.
set -euo pipefail

FALLBACK="Robot-Fallback"

[ "$(id -u)" -ne 0 ] || { echo "Run as your normal user, not root."; exit 1; }
command -v nmcli >/dev/null || { echo "NetworkManager (nmcli) not found."; exit 1; }
sudo -v

# --- Ask the questions first, so a typing mistake costs nothing -------------
# The saved Wi-Fi settings for your normal network must already exist (you typed them in Raspberry Pi Imager).
# This finds them by the network name.
read -r -p "Name of your normal Wi-Fi network (type it exactly): " WIFI_SSID
NORMAL=""
while IFS= read -r uuid; do
  [ -n "$uuid" ] || continue
  if [ "$(nmcli -g 802-11-wireless.ssid connection show uuid "$uuid" 2>/dev/null)" = "$WIFI_SSID" ] \
     && [ "$(nmcli -g 802-11-wireless.mode connection show uuid "$uuid")" = "infrastructure" ]; then
    NORMAL="$(nmcli -g connection.id connection show uuid "$uuid")"
    break
  fi
done < <(nmcli -g UUID,TYPE connection show | awk -F: '$2=="802-11-wireless"{print $1}')
if [ -z "$NORMAL" ]; then
  echo "No saved Wi-Fi profile for '$WIFI_SSID'. Join it first (Imager Wi-Fi settings, or"
  echo "sudo nmcli device wifi connect '<ssid>' --ask), then run this script again."
  exit 1
fi
echo "Using profile: $NORMAL"

while :; do
  read -r -s -p "Hotspot password for $FALLBACK (8-63 characters): " HOTSPOT_PW; echo
  read -r -s -p "Again: " HOTSPOT_PW2; echo
  if [ "$HOTSPOT_PW" != "$HOTSPOT_PW2" ]; then echo "Does not match."; continue; fi
  if [ "${#HOTSPOT_PW}" -lt 8 ] || [ "${#HOTSPOT_PW}" -gt 63 ]; then echo "Needs 8 to 63 characters."; continue; fi
  break
done

# --- Install programs --------------------------------------------------------
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y python3-pip python3-venv git gh swig liblgpio-dev i2c-tools \
  build-essential avahi-daemon openssh-server
sudo systemctl enable --now avahi-daemon

# --- Switch on the serial port and the I2C port (the ways the sensors talk to the Pi) ----
sudo raspi-config nonint do_serial_hw 0      # enable the UART
sudo raspi-config nonint do_serial_cons 1    # no login console on it
sudo raspi-config nonint do_i2c 0            # enable I2C
grep -qx 'dtoverlay=disable-bt' /boot/firmware/config.txt \
  || echo 'dtoverlay=disable-bt' | sudo tee -a /boot/firmware/config.txt >/dev/null
sudo systemctl disable --now hciuart.service 2>/dev/null || true
sudo usermod -aG dialout,gpio,i2c,spi "$USER"

# --- pigpio -----------------------------------------------------------------
# Raspberry Pi OS "Trixie" has no pigpio package. So we build version 79 from its source code and run it as a service.
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
curl -fL https://github.com/joan2937/pigpio/archive/refs/tags/v79.tar.gz -o "$WORK/pigpio.tar.gz"
tar -xzf "$WORK/pigpio.tar.gz" -C "$WORK"
# Its install step also tries to install a Python helper using "distutils", which this Python no longer has.
# The robot gets its Python helper from pip later, so we remove that step.
sed -i '/setup.py install/d' "$WORK/pigpio-79/Makefile"
(cd "$WORK/pigpio-79" && make && sudo make install)
sudo tee /etc/systemd/system/pigpiod.service >/dev/null <<'UNIT'
[Unit]
Description=pigpio daemon
After=network.target

[Service]
Type=forking
ExecStart=/usr/local/bin/pigpiod
ExecStop=/bin/kill -TERM $MAINPID
Restart=on-failure

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable --now pigpiod

# --- Restart the Pi if it freezes, limit the size of the logs, and make SSH wait for the network -----
sudo install -d /etc/systemd/system.conf.d
sudo tee /etc/systemd/system.conf.d/robot-watchdog.conf >/dev/null <<'CONF'
[Manager]
RuntimeWatchdogSec=30s
RuntimeWatchdogPreSec=10s
RebootWatchdogSec=2min
CONF

sudo install -d /etc/systemd/journald.conf.d
sudo tee /etc/systemd/journald.conf.d/robot.conf >/dev/null <<'CONF'
[Journal]
SystemMaxUse=100M
RuntimeMaxUse=50M
MaxRetentionSec=14day
CONF

sudo install -d /etc/systemd/system/ssh.service.d
sudo tee /etc/systemd/system/ssh.service.d/network-online.conf >/dev/null <<'CONF'
[Unit]
After=network-online.target
Wants=network-online.target
CONF

# --- Wi-Fi: keep the normal network, and add the backup hotspot -----------------------
sudo nmcli connection modify "$NORMAL" connection.autoconnect yes connection.autoconnect-retries -1

# "connection add" only saves the hotspot settings. It does not switch the Wi-Fi to hotspot mode, so
# your SSH session stays connected. (The command "nmcli device wifi hotspot" would start the
# hotspot at once and cut you off.)
AP_ARGS=(802-11-wireless.ssid "$FALLBACK" 802-11-wireless.mode ap 802-11-wireless.band bg
         802-11-wireless.channel 6 ipv4.method shared ipv6.method ignore
         wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp
         wifi-sec.psk "$HOTSPOT_PW" connection.autoconnect no)
if nmcli -g connection.id connection show "$FALLBACK" >/dev/null 2>&1; then
  sudo nmcli connection modify "$FALLBACK" "${AP_ARGS[@]}"
else
  sudo nmcli connection add type wifi ifname wlan0 con-name "$FALLBACK" "${AP_ARGS[@]}"
fi
unset HOTSPOT_PW HOTSPOT_PW2

# --- Wi-Fi recovery: try the normal network, wait 60 s, try once more, then start the hotspot ----
printf 'NORMAL=%q\nFALLBACK=%q\n' "$NORMAL" "$FALLBACK" | sudo tee /etc/robot-network.conf >/dev/null
sudo tee /usr/local/sbin/robot-network-recovery.sh >/dev/null <<'SCRIPT'
#!/bin/bash
set -u
. /etc/robot-network.conf

active() { [ "$(nmcli -g GENERAL.STATE connection show "$1" 2>/dev/null)" = "activated" ]; }

active "$NORMAL" && exit 0
active "$FALLBACK" && exit 0

sleep 60
active "$NORMAL" && exit 0

nmcli connection up "$NORMAL" >/dev/null 2>&1 || true
sleep 10
active "$NORMAL" && exit 0

nmcli connection up "$FALLBACK" >/dev/null 2>&1 || true
SCRIPT
sudo chmod 755 /usr/local/sbin/robot-network-recovery.sh

sudo tee /etc/systemd/system/robot-network-recovery.service >/dev/null <<'UNIT'
[Unit]
Description=Robot Wi-Fi recovery check
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/robot-network-recovery.sh
UNIT

sudo tee /etc/systemd/system/robot-network-recovery.timer >/dev/null <<'UNIT'
[Unit]
Description=Check robot Wi-Fi recovery

[Timer]
OnBootSec=30s
OnUnitActiveSec=30s
AccuracySec=5s

[Install]
WantedBy=timers.target
UNIT

sudo systemctl daemon-reload
sudo systemctl daemon-reexec
sudo systemctl restart systemd-journald
sudo systemctl enable --now robot-network-recovery.timer

echo "Setup finished. The Pi restarts next."
