#!/bin/bash
# LAST STEP. Disables SSH password login and root login. Only run this after
# key login has been tested from the laptop (docs/build-guide.md section 1).
# `bash lockdown.sh undo` removes the change; run it from a session that is
# still open, because an established session survives the reload.
set -euo pipefail

CONF=/etc/ssh/sshd_config.d/00-robot-hardening.conf   # 00: sshd keeps the first value it reads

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

# The effective values must say "no"; otherwise another file wins and the lockdown is not real.
EFFECTIVE="$(sudo sshd -T | grep -E '^(passwordauthentication|kbdinteractiveauthentication|permitrootlogin) ')"
echo "$EFFECTIVE"
if [ "$(echo "$EFFECTIVE" | grep -c ' no$')" -ne 3 ]; then
  sudo rm -f "$CONF"
  echo "Effective settings are not all 'no'; change removed."
  exit 1
fi

sudo systemctl reload ssh
echo "Locked down. Test from a new window before closing any open session."
