#!/bin/bash
# Installs t2-fan-helper, the root service that lets the soak console (soak_ui.py) set the fan
# speed by hand, with fail-safes. Needs sudo. Run it again after changing t2_fan_helper.py.
#
#   ./host/install_fan_helper.sh            # install or update, and start it
#   ./host/install_fan_helper.sh --remove   # stop it, remove it, and give the fan back to nvfancontrol
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
DIR=$(cd "$HERE/../workspace" && pwd)/.fan
UNIT=/etc/systemd/system/t2-fan-helper.service

if [ "${1:-}" = "--remove" ]; then
  sudo systemctl disable --now t2-fan-helper.service 2>/dev/null || true
  sudo rm -f /usr/local/sbin/t2-fan-helper "$UNIT"
  sudo systemctl daemon-reload
  sudo systemctl start nvfancontrol.service
  echo "t2-fan-helper removed; nvfancontrol has the fan. $DIR can go: sudo rm -r $DIR"
  exit 0
fi

python3 -B -c 'import ast, sys; ast.parse(open(sys.argv[1]).read(), sys.argv[1])' "$HERE/t2_fan_helper.py"
sudo install -m 755 -o root -g root "$HERE/t2_fan_helper.py" /usr/local/sbin/t2-fan-helper
sed "s#@DIR@#$DIR#" "$HERE/t2-fan-helper.service" | sudo tee "$UNIT" >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable t2-fan-helper.service
sudo systemctl restart t2-fan-helper.service
sleep 2
systemctl --no-pager --lines=5 status t2-fan-helper.service || true
echo "Requests: $DIR/request.json, status: $DIR/status.json"
