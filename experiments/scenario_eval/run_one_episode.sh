#!/bin/bash
# 跑一个 episode。每跑前你必须重启 T2 PX4 SITL（保证 pre_flight_checks_pass=true）。
#
# 用法:
#   bash run_one_episode.sh <scenario> <seed>
# 例:
#   bash run_one_episode.sh citypark 1000
#   bash run_one_episode.sh lake     2000

set -e

SCENARIO=${1:-citypark}
SEED=${2:-1000}

source /opt/ros/humble/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../../ros2/install/setup.bash"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

echo "═════ scenario=$SCENARIO  seed=$SEED ═════"

# 1. 先 reset airsim（runner 内部也会 reset，但提早 reset 可早点观察 PX4 是否就绪）
ros2 service call /airsim_node/reset airsim_interfaces/srv/Reset 2>&1 | tail -2

# 2. 看 PX4 是否 ready
echo ""
echo "--- PX4 status check ---"
timeout 4 ros2 topic echo /fmu/out/vehicle_status 2>&1 \
    | grep -E "^arming_state|^nav_state:|pre_flight_checks_pass" | head -3
echo ""
echo "若 pre_flight_checks_pass=false，请先去 T2 终端 Ctrl+C 重启 PX4，再回来执行下一个 EP。"
echo ""

# 3. 跑一个 EP
ros2 run hw_insight scenario_runner --ros-args \
    -p scenario:="$SCENARIO" \
    -p num_episodes:=1 \
    -p seed_start:=$SEED \
    -p config_path:="$SCRIPT_DIR/scenarios.yaml" \
    -p output_dir:="$SCRIPT_DIR/runs"
