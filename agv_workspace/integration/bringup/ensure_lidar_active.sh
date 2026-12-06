#!/bin/bash
set -u

DOCKER=/opt/feedbot-nav2/docker/docker
SOCK=unix:///run/feedbot-nav2-docker.sock

while true; do
    if timeout 5 "$DOCKER" -H "$SOCK" ps --format '{{.Names}}' 2>/dev/null | grep -qx feedbot-base; then
        state=$(timeout 12 "$DOCKER" -H "$SOCK" exec feedbot-base bash -lc \
            'source /opt/ros/jazzy/setup.bash; timeout 5 ros2 lifecycle get /ltr2_driver 2>/dev/null' \
            2>/dev/null | awk '{print $1}')
        case "$state" in
            unconfigured)
                timeout 20 "$DOCKER" -H "$SOCK" exec feedbot-base bash -lc \
                    'source /opt/ros/jazzy/setup.bash; timeout 15 ros2 lifecycle set /ltr2_driver configure' \
                    >/dev/null 2>&1 || true
                ;;
            inactive)
                timeout 20 "$DOCKER" -H "$SOCK" exec feedbot-base bash -lc \
                    'source /opt/ros/jazzy/setup.bash; timeout 15 ros2 lifecycle set /ltr2_driver activate' \
                    >/dev/null 2>&1 || true
                ;;
        esac
    fi
    sleep 10
done
