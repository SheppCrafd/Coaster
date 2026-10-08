#!/bin/bash
# One-time Raspberry Pi OS (Trixie) setup for the robot. Run on the Pi; see docs/build-guide.md.
set -euo pipefail

sudo apt update && sudo apt full-upgrade -y
sudo apt install -y python3-pip python3-venv git swig liblgpio-dev i2c-tools build-essential

sudo raspi-config nonint do_serial_hw 0      # enable the UART
sudo raspi-config nonint do_serial_cons 1    # no login console on it
sudo raspi-config nonint do_i2c 0            # enable I2C
grep -qx 'dtoverlay=disable-bt' /boot/firmware/config.txt \
  || echo 'dtoverlay=disable-bt' | sudo tee -a /boot/firmware/config.txt >/dev/null
sudo usermod -aG dialout,gpio,i2c,spi "$USER"

# Trixie has no pigpio package: build v79 from source and run it as a service.
cd "$(mktemp -d)"
curl -fL https://github.com/joan2937/pigpio/archive/refs/tags/V79.tar.gz -o pigpio.tar.gz
tar -xzf pigpio.tar.gz
(cd pigpio-79 && make && sudo make install)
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

echo "Done. Reboot the Pi: sudo reboot"
