#!/bin/bash
# THE LAST STEP. It turns off SSH password login and root login. Run it only after you have
# tested key login from the laptop (docs/build-guide.md, section 1.3).
# `bash lockdown.sh undo` reverses it. Run that from a session that is still open,
# because a connection that is already open stays open when the settings reload.
set -euo pipefail

CONF=/etc/ssh/sshd_config.d/00-robot-hardening.conf   # the name starts with 00 because the SSH server keeps the first value it reads

if [ "${1:-}" = "undo" ]; then
  sudo rm -f "$CONF"
  sudo sshd -t && sudo systemctl reload ssh
  echo "Password login restored."
  exit 0
fi

if ! ssh-keygen -lf "$HOME/.ssh/authorized_keys" >/dev/null 2>&1; then
  echo "No valid key in ~/.ssh/authorized_keys. Refusing to lock down."
  exit 1
fi
echo "Keys that will still be able to log in:"
ssh-keygen -lf "$HOME/.ssh/authorized_keys"
read -r -p "Key login already tested from the laptop? Type LOCKDOWN to continue: " ANSWER
[ "$ANSWER" = "LOCKDOWN" ] || { echo "Cancelled."; exit 1; }

sudo tee "$CONF" >/dev/null <<'CONF'
PasswordAuthentication no
KbdInteractiveAuthentication no
PermitRootLogin no
CONF

if ! sudo sshd -t; then
  sudo rm -f "$CONF"
  echo "sshd rejected the config; change removed."
  exit 1
fi

# The settings now in effect must all say "no". If not, another file is overriding this one, and the lockdown is not real.
EFFECTIVE="$(sudo sshd -T | grep -E '^(passwordauthentication|kbdinteractiveauthentication|permitrootlogin) ')"
echo "$EFFECTIVE"
if [ "$(echo "$EFFECTIVE" | grep -c ' no$')" -ne 3 ]; then
  sudo rm -f "$CONF"
  echo "Effective settings are not all 'no'; change removed."
  exit 1
fi

sudo systemctl reload ssh
echo "Locked down. Test from a new window before closing any open session."
