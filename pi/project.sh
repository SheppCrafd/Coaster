#!/bin/bash
# Install the robot software on the Pi: GitHub login, clone, virtual environment, imports.
# The repository is private, so the clone needs `gh auth login` first.
# Run on the Pi after setup.sh and a reboot; see docs/build-guide.md.
set -euo pipefail

REPO="SheppCrafd/lidar-vs-ultrasonic"
DEST="$HOME/robot"

if ! gh auth status >/dev/null 2>&1; then
  # Prints a one-time code and a URL; open the URL in a browser on the laptop.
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
