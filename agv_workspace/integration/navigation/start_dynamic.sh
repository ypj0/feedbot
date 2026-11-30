#!/bin/bash
set -euo pipefail

MAPS=/opt/feedbot-maps
NAVCFG=/opt/feedbot-navigation
WORK=/opt/feedbot-integration/releases/20261124-base-v16-amcl-cadence
DOCKER=/opt/feedbot-nav2/docker/docker
SOCK=unix:///run/feedbot-nav2-docker.sock

map_name=$(cat "$MAPS/current_map.txt" 2>/dev/null | tr -d '[:space:]' || true)
if [ -z "$map_name" ] || [ ! -f "$MAPS/$map_name/feedbot.yaml" ]; then
    map_name=''
    for entry in "$MAPS"/*; do
        [ -d "$entry" ] || continue
        [ -f "$entry/feedbot.yaml" ] || continue
        map_name=$(basename "$entry")
        break
    done
fi

if [ -z "$map_name" ]; then
    echo "feedbot-navigation: no valid map in $MAPS" >&2
    exit 1
fi

exec "$DOCKER" -H "$SOCK" run --rm \
    --name feedbot-navigation --stop-signal SIGINT --network host --ipc host \
    -e ROS_DOMAIN_ID=89 \
    -e ROS_LOCALHOST_ONLY=0 \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e RMW_FASTRTPS_PUBLICATION_MODE=SYNCHRONOUS \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/work/agv_workspace/integration/mapping/config/dds_loopback.xml \
    -v "$MAPS:$MAPS:ro" \
    -v "$MAPS/$map_name:/maps:ro" \
    -v "$NAVCFG:/navcfg:ro" \
    -v "$WORK:/work:ro" \
    --entrypoint /bin/bash feedbot-navigation:jazzy-20261122 -c \
    'source /opt/ros/jazzy/setup.bash; exec ros2 launch /navcfg/navigation_cartographer.launch.py params_file:=/navcfg/nav2.yaml map:=/maps/feedbot.yaml use_sim_time:=false'
