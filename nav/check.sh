#!/bin/bash
# Full navigation check: map the warehouse, then restart from an unknown spot and reach N goals.  nav/check.sh [map|localize|mission] [N] [launch args]
cd "$(dirname "$0")/.."; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
what=${1:-map}; mode=${what/mission/localize}; n=${2:-20}; shift 2 2>/dev/null; log=${LOG:-/tmp/zing_nav_$what.log}
pgrep -f "^python3 .*nav/sim_node.py" > /dev/null && { echo "a simulator is already running: two would mix their positions"; exit 1; }
setsid ros2 launch nav/nav.launch.py mode:=$mode "$@" > "$log" 2>&1 & pid=$!
[ -n "$REC_NAV" ] && { python3 nav/record_nav.py "$REC_NAV" > "$log.rec" 2>&1 & rec=$!; }
trap '[ -n "$rec" ] && kill -INT $rec; kill -INT -$pid 2>/dev/null; sleep 4; kill -TERM -$pid 2>/dev/null; sleep 10; kill -KILL -$pid 2>/dev/null' EXIT      # RTAB-Map saves its map on SIGINT
if [ "$what" = mission ]; then python3 nav/mission.py; elif [ "$mode" = map ]; then python3 nav/check_nav.py explore "$n"; else python3 nav/check_nav.py goals "$n"; fi
