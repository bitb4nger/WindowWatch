#!/usr/bin/env bash
# Installs dependencies and the systemd service. Run from the repo folder on the Pi:
#   ./install.sh
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)"

sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy python3-paho-mqtt

if [ ! -f "$DIR/config.toml" ]; then
  cp "$DIR/config.example.toml" "$DIR/config.toml"
  TOPIC="ww-$(python3 -c 'import secrets; print(secrets.token_hex(8))')"
  sed -i "s/ww-CHANGE-ME-to-something-random/$TOPIC/" "$DIR/config.toml"
  echo "Created config.toml with ntfy topic: $TOPIC"
  echo "Subscribe to that topic in the ntfy phone app."
fi

sed -e "s|__USER__|$USER|" -e "s|__DIR__|$DIR|g" "$DIR/windowwatch.service" \
  | sudo tee /etc/systemd/system/windowwatch.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable windowwatch
echo
echo "Installed. Draw your zones first, then: sudo systemctl start windowwatch"
echo "Logs: journalctl -u windowwatch -f"
