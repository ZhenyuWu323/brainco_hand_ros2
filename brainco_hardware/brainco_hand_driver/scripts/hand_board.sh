#!/usr/bin/env bash
# This driver on a Booster T2 hand board, beside Booster's own, whose files stay untouched. Run as root there.
#
# Usage: hand_board.sh build   copy Booster's install folder and put this driver's plugin into the copy
#        hand_board.sh try     use the copy until the next reboot; goes back by itself when the hand does not start
#        hand_board.sh keep    use the copy from every start on
#        hand_board.sh back    use Booster's driver again
#        hand_board.sh status  which driver runs, the link's speed, and what the driver logged since it started
#
# try, keep and back restart the hand's services: the fingers can move. With the copy, the driver's service calls
# two more before each start: wait-clock, until the board's clock is set, and slow-link, the CAN chip at 10 MHz.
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
clock_timeout=120 # s
spi=0x340500 # controller of the CAN chip's link, a DesignWare SSI with a 100 MHz clock; its registers follow
kernel_divider=6 # 16.7 MHz, from the device tree; reads wrong bits on a warm board
slow_divider=10 # 10 MHz, the board maker's value for this chip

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

# The board starts in the year 2000 and gets its time from the main computer. A jump of the clock while the
# control loop runs makes it lose its pace. Returns after clock_timeout even without the right time.
wait_clock() {
  for _ in $(seq "$clock_timeout"); do
    [ "$(date +%Y)" = 2000 ] || return 0
    sleep 1
  done
  echo "the clock is not set after $clock_timeout s; the driver starts all the same"
}

divider() {
  echo $(($(devmem ${spi}14 32)))
}

# Puts the link to the CAN chip at 100 MHz / <divider>, until the next reboot or call. No driver may use can0 meanwhile.
set_link() {
  [[ "$(readlink -f /sys/class/net/can0/device)" == *"/${spi#0x}00.spi/"* ]] || { echo "can0 is not on the expected link; its speed stays"; return 1; }
  [ "$(divider)" != "$1" ] || return 0
  ip link set can0 down
  sleep 0.3 # the last transfer ends
  if ip link show can0 | grep -q 'state DOWN'; then
    # The divider can be written only while the controller is off.
    devmem ${spi}08 32 0
    devmem ${spi}14 32 "$1"
    devmem ${spi}08 32 1
  fi
  ip link set can0 up
  [ "$(divider)" = "$1" ] || { echo "the link's speed was not taken, divider $(divider)"; return 1; }
}

stop_driver() {
  systemctl stop "$manager"
  for _ in $(seq 20); do
    systemctl is-active --quiet "$driver" || return 0
    sleep 1
  done
  return 1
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
  # The wait counts as part of the service's start, for which Booster allows 20 s.
  cat > "$conf" <<EOF
[Service]
Environment=REVO2_INSTALL_PREFIX=$own_install
TimeoutStartSec=$((clock_timeout + 20))
ExecStartPre=-$script wait-clock
ExecStartPre=-$script slow-link
EOF
  restart
  if ! started_since "$since"; then
    back
    systemctl stop revo2-own-driver-back.timer
    die "the hand did not start with this driver; Booster's is back"
  fi
  systemctl stop revo2-own-driver-back.timer
  status
}

back() {
  rm -f "$trial_conf" "$lasting_conf"
  { stop_driver && set_link "$kernel_divider"; } || echo "the link's speed is back after the next reboot"
  restart
  echo "Booster's driver is in use"
}

status() {
  local pid
  echo "services: $(systemctl is-active "$manager" "$driver" | tr '\n' ' ')"
  pid="$(pgrep -f 'controller_manager/ros2_control_node' | head -1 || true)"
  echo "link to the CAN chip: 100 MHz / $(divider)"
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
  wait-clock) wait_clock ;;
  slow-link) set_link "$slow_divider" ;;
  *) sed -n '2,11p' "${BASH_SOURCE[0]}"; exit 2 ;;
esac
