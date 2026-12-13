#!/bin/bash
# `manibot` — run the mobile manipulator from the LAPTOP.
# The robot does SLAM / navigation / arm; the laptop shows RViz and does teleop.
# Robot-side parts are started over SSH and keep running if the SSH link drops.
#
#   manibot map          Robot: SLAM.  Laptop: RViz + keyboard teleop.
#                        Ctrl+C ends teleop → asks a name → the map is saved on the robot
#                        and becomes the current map → everything stops.
#   manibot waypoints [MAP]   MAP or, if not given, the last map (used or saved).
#                        Robot: navigation on that map.  Laptop: RViz + a prompt:
#                        set the start pose in RViz, move the robot (RViz goal, or `t` here
#                        for teleop), then type loading_area / red / green / blue.
#   manibot run [MAP]    MAP with its waypoints or, if not given, the last map that has waypoints.
#                        Robot: navigation + waypoint navigator + arm.  Laptop: RViz.
#                        Set the start pose in RViz, then ENTER here for each cube.
#                        Ctrl+C stops everything.
#
#   manibot teleop       Keyboard teleop only
#   manibot maps         List the maps, their waypoints and the current one
#   manibot wp           Show the current map and its waypoints
#   manibot usemap NAME  Choose another saved map
#   manibot status       What runs on the robot
#   manibot stop         Stop everything on the robot (and RViz here)
#   manibot update       Get the newest version of this script from the robot
#   manibot setip IP     Use this IP instead of the name manibot.local (auto = name again)
#   manibot sync         Make the laptop's copies equal to the robot's (final) code and rebuild:
#                        ~/manibot_ws/src, ~/manibot_arm_ws/src, ~/armbot_mani_docker, this script.
#                        Laptop-only files are kept (nothing is deleted).
#
# Robot address: the SSH entry "manibot" in ~/.ssh/config (HostName manibot.local,
# found by name, so a new IP from the router doesn't matter). If the name can't be
# found on some network:  manibot setip 192.168.x.y   (on the robot: hostname -I)
#                         manibot setip auto            (back to the name)
# This file is kept in the robot's git: manibot_bringup/scripts/manibot_laptop.sh

ROBOT=${ROBOT:-manibot}                    # ~/.ssh/config entry (manibot.local)
IP_FILE=~/.manibot_robot_ip                # set by `manibot setip IP`
SSH_OPTS=(-o ConnectTimeout=8 -o ServerAliveInterval=5)
[ -s "$IP_FILE" ] && SSH_OPTS+=(-o HostName="$(cat "$IP_FILE")")
RCMD='~/manibot_ws/src/manibot_bringup/scripts/robot.sh'
LOCAL_WS=~/manibot_ws

source /opt/ros/jazzy/setup.bash
[ -f "$LOCAL_WS/install/setup.bash" ] && source "$LOCAL_WS/install/setup.bash"
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

robot() { ssh "${SSH_OPTS[@]}" "$ROBOT" "$RCMD $*"; }

RVIZ_PID=""
rviz_start() {                       # rviz_start slam|navigation
    if [ -z "$DISPLAY" ]; then echo "ℹ️  No screen — RViz not started."; return; fi
    mkdir -p ~/.manibot_logs
    setsid ros2 launch manibot_visualization "$1_display.launch.py" > ~/.manibot_logs/rviz.log 2>&1 &
    RVIZ_PID=$!
    echo "🖥️  RViz ($1) started on the laptop"
}
rviz_stop() { [ -n "$RVIZ_PID" ] && kill -INT -- "-$RVIZ_PID" 2>/dev/null; RVIZ_PID=""; }
finish() {                           # stop robot side + RViz (runs once)
    trap '' INT TERM HUP             # more Ctrl+C / closing the window can't cut the cleanup short
    trap - EXIT
    echo; echo "⏳ Stopping the robot side — please wait..."
    robot stop; rviz_stop
}
teleop() {
    echo "🎮 Keyboard teleop — Ctrl+C to end it."
    trap 'true' INT
    if [ -x "$LOCAL_WS/install/manibot_drivers/lib/manibot_drivers/teleop_node.py" ]; then
        ros2 run manibot_drivers teleop_node.py
    else
        ros2 run teleop_twist_keyboard teleop_twist_keyboard
    fi
    stty sane 2>/dev/null
}
need_robot() {
    ssh "${SSH_OPTS[@]}" -o BatchMode=yes "$ROBOT" true 2>/dev/null && return
    echo "❌ Cannot reach the robot ($( [ -s "$IP_FILE" ] && cat "$IP_FILE" || echo manibot.local ))."
    echo "   Robot on and on the same Wi-Fi? If the name doesn't work on this network,"
    echo "   read the IP on the robot (hostname -I) and run:  manibot setip <IP>"
    exit 1
}

cmd=${1:-help}; shift || true
case "$cmd" in
map)
    need_robot
    robot start slam || exit 1
    trap finish INT TERM HUP EXIT
    rviz_start slam
    sleep 4
    echo; echo "Drive the robot around until the map is complete, then Ctrl+C."
    teleop
    trap finish INT TERM HUP EXIT
    echo; read -r -p "💾 Name for this map (ENTER = don't save): " name
    [ -n "$name" ] && robot savemap "$name"
    ;;
waypoints)
    need_robot
    MAP=${1:-$(robot current)}
    robot usemap "$MAP" || exit 1
    robot start nav || exit 1
    trap finish INT TERM HUP EXIT
    rviz_start navigation
    echo
    echo "1. In RViz set the start pose (2D Pose Estimate)."
    echo "2. Move the robot to a spot: RViz Nav2 Goal, or type t here for keyboard teleop."
    echo "3. Type the spot's name: loading_area, red, green or blue.   list = show, q = done"
    while true; do
        echo; read -r -p "📍 name (t = teleop, list, q): " wpn || break
        case "$wpn" in
            q|quit|exit) break ;;
            t) teleop; trap finish INT TERM HUP EXIT ;;
            list|"") robot wp ;;
            *) robot savewp "$wpn" ;;
        esac
    done
    robot wp
    ;;
run)
    need_robot
    MAP=${1:-$(robot runmap)} || exit 1
    [ -n "$MAP" ] || exit 1
    robot usemap "$MAP" || exit 1
    robot wp
    robot start nav || exit 1
    robot start navigator || { robot stop; exit 1; }
    trap finish INT TERM HUP EXIT
    rviz_start navigation
    echo; echo "👉 Set the start pose in RViz (2D Pose Estimate), then press ENTER below for each cube."
    echo "🦾 Arm:"
    trap 'true' INT                  # Ctrl+C goes to the arm (stops it), then we stop the rest
    ssh -t "${SSH_OPTS[@]}" "$ROBOT" '~/armbot_docker/pick.sh -p auto_start:=false'
    trap finish INT TERM HUP EXIT
    ;;
teleop)   teleop ;;
wp)       robot wp ;;
maps)     robot maps ;;
usemap)   robot usemap "$1" ;;
status)   robot status ;;
stop)     robot stop ;;
setip)
    if [ "$1" = auto ] || [ -z "$1" ]; then rm -f "$IP_FILE"; echo "✅ Using the name manibot.local"
    else echo "$1" > "$IP_FILE"; echo "✅ Using IP $1 (manibot setip auto = back to the name)"; fi
    ssh -o HostName="${1/auto/manibot.local}" -o BatchMode=yes -o ConnectTimeout=6 "$ROBOT" true 2>/dev/null \
        && echo "   Robot reachable." || echo "   ⚠️ Robot not reachable there (yet)."
    ;;
sync)
    need_robot
    EX=(--exclude=.git --exclude=__pycache__ --exclude='*.pyc' --exclude=venv --exclude='*.onnx'
        --exclude='*.onnx.data' --exclude='*.engine' --exclude='*.db' --exclude=build --exclude=install --exclude=log)
    RS=(rsync -rlptc --itemize-changes "${EX[@]}" -e "ssh ${SSH_OPTS[*]}")
    pull() {   # pull ROBOT_DIR LAPTOP_DIR
        [ -d "$2" ] || { echo "   (skipped, $2 does not exist)"; return; }
        local n; n=$("${RS[@]}" "$ROBOT:$1/" "$2/" | grep -c '^>f')
        echo "   $2 ← robot:$1   ($n files updated)"
    }
    echo "🔄 Robot → laptop:"
    pull manibot_ws/src                  "$LOCAL_WS/src"
    pull armbot_docker/armbot_mani_ws/src ~/manibot_arm_ws/src
    pull armbot_docker                    ~/armbot_mani_docker
    scp -q "${SSH_OPTS[@]}" "$ROBOT:manibot_ws/src/manibot_bringup/scripts/manibot_laptop.sh" "$0.new" \
        && chmod +x "$0.new" && mv "$0.new" "$0" && echo "   $0 updated"
    echo "🔨 Rebuilding on the laptop..."
    (cd "$LOCAL_WS" && colcon build --packages-select manibot_bringup manibot_drivers manibot_navigation \
        manibot_visualization manibot_vision 2>&1 | tail -1)
    [ -d ~/manibot_arm_ws/src ] && (cd ~/manibot_arm_ws && colcon build --packages-select arm_control_py moveit_config 2>&1 | tail -1)
    echo "✅ Laptop has the robot's final code."
    ;;
update)
    scp -q "${SSH_OPTS[@]}" "$ROBOT:manibot_ws/src/manibot_bringup/scripts/manibot_laptop.sh" "$0.new" \
        && chmod +x "$0.new" && mv "$0.new" "$0" && echo "✅ Updated $0" ;;
*)        sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
