#!/bin/bash
# Installs the robot's program on the Pi: it logs in to GitHub, downloads the code, makes a private
# Python workspace (a "virtual environment"), installs the packages, and checks that they load.
# The code is in a private repository, so the download needs `gh auth login` first.
# Run it on the Pi after setup.sh and the restart. pi/install.ps1 runs it for you; see docs/build-guide.md.
set -euo pipefail

REPO="SheppCrafd/lidar-vs-ultrasonic"
DEST="$HOME/robot"

if ! gh auth status >/dev/null 2>&1; then
  # This prints a short code and a web address. Open the address in a browser on your laptop and type in the code.
  gh auth login --hostname github.com --git-protocol https --web
fi

if [ -d "$DEST/.git" ]; then
  echo "$DEST already exists; leaving it alone."
else
  gh repo clone "$REPO" "$DEST"
fi

cd "$DEST"
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
pip install -r src/robot/requirements-pi.txt
python -c "import serial, gpiozero, lgpio, smbus2, pigpio, numpy; print('ALL ROBOT PYTHON PACKAGES OK')"
git status
git branch --show-current
