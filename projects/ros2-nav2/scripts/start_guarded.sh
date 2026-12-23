#!/usr/bin/env bash
set -eo pipefail


MAP="${EVI_NAV_MAP:-/home/wheeltec/evi/a3_nav2/map_a4_20261018.yaml}"
PARAMS="${EVI_NAV_PARAMS:-/home/wheeltec/evi/a3_nav2/param_mini_akm_a3.yaml}"
USART_PORT="${EVI_BASE_USART:-/dev/ttyACM0}"

DIR="$(cd "$(dirname "$0")" && pwd)"
LAUNCH_DIR="$DIR"
if [[ ! -f "$DIR/guarded.launch.py" ]]; then LAUNCH_DIR="$DIR/../launch"; fi
mode=()
entry=guarded.launch.py
args=(map:="$MAP" params:="$PARAMS")
if [[ "${1:-}" == --mapping ]]; then
  shift
  mode=(--mapping)
  entry=evi_mapping_bringup.launch.py
  args=()
fi
if (( $# > 1 )); then exit 2; fi
case "${1:-}" in
  --check-map) [[ -z "${mode[*]}" ]] || exit 2
               exec python3 "$DIR/map_preflight.py" "$MAP" "$PARAMS" ;;
  --check-only|--launch|"") ;;
  *) echo "Unknown option" >&2; exit 2 ;;
esac
test -r "$LAUNCH_DIR/guarded.launch.py" && test -r "$LAUNCH_DIR/$entry" || exit 2
command -v fuser >/dev/null
command -v flock >/dev/null
source /opt/tros/humble/setup.bash
source "${EVI_NAV_SETUP:-/home/wheeltec/evi/evi_nav_ws/install/setup.bash}"
source /home/wheeltec/wheeltec_ros2/install/setup.bash
python3 "$DIR/nav_preflight.py" "${mode[@]}" "$MAP" "$PARAMS" "$USART_PORT"
if [[ "${1:-}" != "--launch" ]]; then exit 0; fi

export ROS_DOMAIN_ID="${EVI_ROS_DOMAIN_ID:-59}"
export ROS_LOCALHOST_ONLY="${EVI_ROS_LOCALHOST_ONLY:-1}"

# Never kill unrelated preview processes or remove shared DDS files.
exec 9>>"$HOME/.evi-drive.lock"
flock -n 9 || { echo "Another drive stack is active" >&2; exit 1; }
for dev in "$USART_PORT" /dev/wheeltec_lidar; do
  if fuser "$dev" >/dev/null 2>&1; then echo "Device busy: $dev" >&2; exit 1; fi
done
exec ros2 launch "$LAUNCH_DIR/$entry" "${args[@]}" usart_port:="$USART_PORT"
