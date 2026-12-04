#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
TARGET_USER="${SUDO_USER:-$(whoami)}"
TARGET_HOME="$(eval echo "~${TARGET_USER}")"

echo "Memasang systemd autostart AGV:"
echo "  User     : ${TARGET_USER}"
echo "  Repo Dir : ${REPO_DIR}"

for svc in agv-ros.service agv-dashboard.service; do
  sed \
    -e "s|User=arashi|User=${TARGET_USER}|g" \
    -e "s|Group=arashi|Group=${TARGET_USER}|g" \
    -e "s|HOME=/home/arashi|HOME=${TARGET_HOME}|g" \
    -e "s|/home/arashi/agv-project|${REPO_DIR}|g" \
    "${SCRIPT_DIR}/${svc}" | sudo tee "/etc/systemd/system/${svc}" > /dev/null
done

sudo systemctl daemon-reload
sudo systemctl enable --now agv-ros.service agv-dashboard.service

echo ""
echo "Status service:"
sudo systemctl --no-pager status agv-ros.service agv-dashboard.service || true
