#!/usr/bin/env bash
# This driver on a Booster T2 hand board, beside Booster's own, whose files stay untouched. Run as root there.
#
# Usage: hand_board.sh build   copy Booster's install folder and put this driver's plugin into the copy
#        hand_board.sh try     use the copy until the next reboot; goes back by itself when the hand does not start
#        hand_board.sh keep    use the copy from every start on
#        hand_board.sh back    use Booster's driver again
#        hand_board.sh status  which driver runs, and what it logged since it started
#
# try, keep and back restart the hand's services: the fingers can move.
set -euo pipefail

package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
script="$package_dir/scripts/hand_board.sh"
booster_install=/root/booster/BoosterHal/revo2_official/install
own_install="$package_dir/board_install"
plugin=brainco_hand_driver/lib/libbrainco_hand_driver.so
sdk_md5=97fab73210df3c353c833e96ef7fda1a # v2.0.2 for aarch64
manager=booster-hand-manager-vendor.service
driver=brainco-revo-hand.service
trial_conf=/run/systemd/system/$driver.d/50-own-driver.conf
lasting_conf=/etc/systemd/system/$driver.d/50-own-driver.conf
start_timeout=60 # s

die() {
  echo "$*" >&2
  exit 1
}

build() {
  [ "$(md5sum < "$booster_install/brainco_hand_driver/lib/libbc_stark_sdk.so" | cut -d' ' -f1)" = "$sdk_md5" ] \
    || die "Booster's SDK library is not v2.0.2"
  rm -rf "$own_install"
  cp -a "$booster_install" "$own_install"
  nice -n 19 "$package_dir/scripts/build_plugin.sh" "$own_install/brainco_hand_driver/lib" "$own_install/$plugin"
  set +u
  source /opt/ros/humble/setup.bash
  source "$own_install/setup.bash"
  set -u
  [ "$(ros2 pkg prefix brainco_hand_driver)" = "$own_install/brainco_hand_driver" ] || die "the copy is not found by ROS"
  local missing
  missing="$(ldd -r "$own_install/$plugin" 2>&1 | grep -E 'not found|undefined' || true)"
  [ -z "$missing" ] || die "the plugin does not load: $missing"
  echo "built $own_install/$plugin"
}

restart() {
  systemctl daemon-reload
  systemctl restart "$manager"
}

# The driver's log since <time>, waiting for its first start.
started_since() {
  for _ in $(seq "$start_timeout"); do
    if journalctl -u "$driver" --since "$1" --no-pager -o cat | grep -q 'Hardware activated successfully'; then
      return 0
    fi
    sleep 1
  done
  return 1
}

use_own() {
  local conf="$1" since
  [ -f "$own_install/$plugin" ] || die "build first"
  since="$(date '+%F %T')"
  # Goes back when this script dies on the way, for example with the connection.
  systemctl stop revo2-own-driver-back.timer 2>/dev/null || true
  systemd-run --quiet --on-active=180 --unit=revo2-own-driver-back "$script" back
  mkdir -p "$(dirname "$conf")"
  printf '[Service]\nEnvironment=REVO2_INSTALL_PREFIX=%s\n' "$own_install" > "$conf"
  restart
  if ! started_since "$since"; then
    back
    die "the hand did not start with this driver; Booster's is back"
  fi
  systemctl stop revo2-own-driver-back.timer
  status
}

back() {
  rm -f "$trial_conf" "$lasting_conf"
  restart
  echo "Booster's driver is in use"
}

status() {
  local pid
  echo "services: $(systemctl is-active "$manager" "$driver" | tr '\n' ' ')"
  pid="$(pgrep -f 'controller_manager/ros2_control_node' | head -1 || true)"
  [ -z "$pid" ] || echo "plugin in use: $(grep -m1 -o '/.*libbrainco_hand_driver.so' "/proc/$pid/maps")"
  journalctl -u "$driver" --since "$(systemctl show "$driver" -p ActiveEnterTimestamp --value)" --no-pager -o cat \
    | grep -E 'activated|damaged|answer|no data|ERROR' | tail -20 || true
}

case "${1:-}" in
  build) build ;;
  try) use_own "$trial_conf" ;;
  keep) use_own "$lasting_conf" ;;
  back) back ;;
  status) status ;;
  *) sed -n '2,11p' "${BASH_SOURCE[0]}"; exit 2 ;;
esac
