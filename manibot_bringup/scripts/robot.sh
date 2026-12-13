#!/bin/bash
# `robot` — robot-side part of the mobile manipulator (SLAM and navigation run
# here; RViz, teleop and the operator use the laptop command `manibot`, which
# calls this script over SSH).
#
#   robot start slam         SLAM (bringup + slam_toolbox), detached
#   robot start nav          Navigation (bringup + Nav2 + AMCL) on the current map, detached
#   robot start navigator    Waypoint navigator (drives to loading_area/red/green/blue), detached
#   robot stop               Stop everything started with `robot start`
#   robot status             What is running
#   robot savemap NAME       Save the running SLAM map and make it the current map
#   robot savewp NAME        Save the robot's current pose as waypoint NAME (nav must run)
#   robot usemap NAME        Make an existing map the current map
#   robot wp                 Show the current map and its waypoints
#   robot maps               List maps, their waypoints, the current one
#   robot current            Name of the current (last used or saved) map
#   robot runmap             Map for a run: the current map if it has waypoints, else the
#                            last map whose waypoints were recorded
#
# Detached processes survive an SSH drop. Logs: ~/robot_logs/<time>/
# Maps: ~/manibot_ws/src/manibot_navigation/maps/NAME.yaml, waypoints NAME_waypoints.yaml

WS=~/manibot_ws
MAPS=$WS/src/manibot_navigation/maps
CURRENT_FILE=~/.manibot_current_map
LAST_WP_FILE=~/.manibot_last_waypoints_map                     # map of the last `savewp`
OLD_WAYPOINTS=$WS/src/manibot_drivers/config/waypoints.yaml     # the 3 waypoints recorded before (BUE)
RUN_DIR=~/.manibot_run                                          # pid + log-dir files of detached parts
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
mkdir -p "$RUN_DIR"
# After a reboot the old pid files are meaningless (a pid may now belong to
# something else): forget them when the boot id changed.
BOOT_ID=$(cat /proc/sys/kernel/random/boot_id 2>/dev/null)
if [ "$(cat "$RUN_DIR/boot_id" 2>/dev/null)" != "$BOOT_ID" ]; then
    rm -f "$RUN_DIR"/*.pid "$RUN_DIR/logdir"; echo "$BOOT_ID" > "$RUN_DIR/boot_id"
fi

current_map() { local n; n=$(cat "$CURRENT_FILE" 2>/dev/null); echo "${n:-BUE}"; }
waypoints_file() {
    local f="$MAPS/$1_waypoints.yaml"
    if [ ! -f "$f" ] && [ "$1" = "BUE" ] && [ -f "$OLD_WAYPOINTS" ]; then
        cp "$OLD_WAYPOINTS" "$f"
        echo "ℹ️  Using the waypoints recorded before (manibot_drivers/config/waypoints.yaml) for map BUE" >&2
    fi
    echo "$f"
}
wp_names() {                       # names recorded in a waypoint file (empty if none)
    [ -f "$1" ] || return 0
    python3 -c "import sys; sys.path.insert(0, '$HERE'); import save_waypoint as s; print(' '.join(s.load(sys.argv[1])))" "$1" 2>/dev/null
}
map_list() { ls -t "$MAPS"/*.yaml 2>/dev/null | grep -v '_waypoints\.yaml$' | while read -r y; do basename "$y" .yaml; done; }
check_name() { [[ "$1" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "❌ Use letters, digits, _ or - (got '$1')"; exit 1; }; }
commit() {
    (cd "$WS/src" && git add -A manibot_navigation/maps >/dev/null 2>&1 \
        && git -c user.name="mohamed saber" -c user.email=robot@local commit -qm "$1" >/dev/null 2>&1) || true
}
alive() { local p; p=$(cat "$RUN_DIR/$1.pid" 2>/dev/null) && kill -0 "$p" 2>/dev/null; }
log_dir() {                        # one log folder per session (reused until `robot stop`)
    local d; d=$(cat "$RUN_DIR/logdir" 2>/dev/null)
    if [ -z "$d" ] || [ ! -d "$d" ]; then d=~/robot_logs/$(date +%Y%m%d_%H%M%S); mkdir -p "$d"; echo "$d" > "$RUN_DIR/logdir"; fi
    echo "$d"
}
start_part() {                     # start_part NAME command...
    local name=$1; shift
    if alive "$name"; then echo "ℹ️  $name already running"; return 0; fi
    local d; d=$(log_dir)
    setsid nohup "$@" > "$d/$name.log" 2>&1 < /dev/null &
    echo $! > "$RUN_DIR/$name.pid"
    echo "🚀 $name started on the robot   (log: $d/$name.log)"
}
stop_all() {
    local any=0 pids=()
    for f in "$RUN_DIR"/*.pid; do
        [ -e "$f" ] || continue
        local p; p=$(cat "$f"); pids+=("$p"); any=1
        kill -INT -- "-$p" 2>/dev/null
    done
    for _ in $(seq 1 20); do
        local up=0; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && up=1; done
        [ $up -eq 0 ] && break; sleep 0.5
    done
    for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
    rm -f "$RUN_DIR"/*.pid "$RUN_DIR/logdir" "$RUN_DIR/nav.map"
    # Safety sweep: robot parts started some other way, or whose pid file got lost.
    local pat="ros2 launch manibot_bringup|manibot_drivers waypoint_nav.py|lib/manibot_drivers/waypoint_nav.py"
    if pgrep -f "$pat" >/dev/null; then
        any=1; pkill -INT -f "$pat"
        for _ in $(seq 1 20); do pgrep -f "$pat" >/dev/null || break; sleep 0.5; done
        pkill -KILL -f "$pat" 2>/dev/null || true
    fi
    [ $any -eq 1 ] && echo "🛑 Robot side stopped" || echo "ℹ️  Nothing was running"
}

cmd=${1:-help}; shift || true
case "$cmd" in
start)
    case "$1" in
    slam)
        alive nav && { echo "❌ Navigation is running — robot stop first"; exit 1; }
        start_part slam ros2 launch manibot_bringup slam.launch.py ;;
    nav)
        alive slam && { echo "❌ SLAM is running — save the map and robot stop first"; exit 1; }
        name=$(current_map)
        [ -f "$MAPS/$name.yaml" ] || { echo "❌ Map $MAPS/$name.yaml not found (robot usemap NAME)"; exit 1; }
        if alive nav; then
            running=$(cat "$RUN_DIR/nav.map" 2>/dev/null)
            if [ -n "$running" ] && [ "$running" != "$name" ]; then
                echo "❌ Navigation is already running on map '$running' — stop it first (manibot stop)"; exit 1
            fi
        fi
        echo "🗺️  Map: $name"
        start_part nav ros2 launch manibot_bringup differential_navigation.launch.py map:="$MAPS/$name.yaml"
        echo "$name" > "$RUN_DIR/nav.map" ;;
    navigator)
        name=$(current_map); WPF=$(waypoints_file "$name")
        python3 "$HERE/save_waypoint.py" --list "$WPF"
        start_part navigator ros2 run manibot_drivers waypoint_nav.py --ros-args -p waypoints_file:="$WPF" ;;
    *) echo "usage: robot start slam|nav|navigator"; exit 1 ;;
    esac ;;
stop)   stop_all ;;
status)
    for n in slam nav navigator; do alive $n && echo "  $n: running" || echo "  $n: -"; done
    echo "  map: $(current_map)   logs: $(cat "$RUN_DIR/logdir" 2>/dev/null || echo -)" ;;
savemap)
    [ -n "$1" ] || { echo "usage: robot savemap NAME"; exit 1; }
    check_name "$1"
    echo "💾 Saving map '$1' on the robot..."
    if ros2 run nav2_map_server map_saver_cli -f "$MAPS/$1" --ros-args -p save_map_timeout:=10.0 >/dev/null 2>&1 \
       && [ -f "$MAPS/$1.yaml" ]; then
        echo "$1" > "$CURRENT_FILE"; commit "map $1"
        echo "✅ Map saved: $MAPS/$1.yaml — it is now the current map."
    else
        echo "❌ Saving failed (is SLAM running?)"; exit 1
    fi ;;
usemap)
    [ -n "$1" ] && [ -f "$MAPS/$1.yaml" ] || { echo "❌ No map '$1'. Maps: $(map_list | tr '\n' ' ')"; exit 1; }
    echo "$1" > "$CURRENT_FILE"; echo "🗺️  Map: $1" ;;
current) current_map ;;
maps)
    cur=$(current_map); waypoints_file BUE >/dev/null 2>&1
    echo "   map                   saved        waypoints"
    map_list | while read -r n; do
        w=$(wp_names "$MAPS/${n}_waypoints.yaml")
        printf "%s %-21s %s   %s\n" "$([ "$n" = "$cur" ] && echo '▶' || echo ' ')" "$n" "$(date -r "$MAPS/$n.yaml" +%Y-%m-%d)" "${w:--}"
    done
    echo "  (▶ = current map)" ;;
runmap)
    cur=$(current_map); waypoints_file BUE >/dev/null 2>&1
    if [ -f "$MAPS/$cur.yaml" ] && [ -n "$(wp_names "$MAPS/${cur}_waypoints.yaml")" ]; then echo "$cur"; exit 0; fi
    last=$(cat "$LAST_WP_FILE" 2>/dev/null)
    for w in ${last:+"$MAPS/${last}_waypoints.yaml"} $(ls -t "$MAPS"/*_waypoints.yaml 2>/dev/null); do
        n=$(basename "$w" _waypoints.yaml)
        if [ -f "$MAPS/$n.yaml" ] && [ -n "$(wp_names "$w")" ]; then
            echo "ℹ️  Map '$cur' has no waypoints yet — using '$n', the last map with waypoints" >&2
            echo "$n"; exit 0
        fi
    done
    echo "❌ No map has waypoints yet — record them with: manibot waypoints MAP" >&2; exit 1 ;;
wp)
    name=$(current_map); echo "🗺️  Current map: $name"
    python3 "$HERE/save_waypoint.py" --list "$(waypoints_file "$name")" ;;
savewp)
    [ -n "$1" ] || { echo "usage: robot savewp loading_area|red|green|blue"; exit 1; }
    check_name "$1"; name=$(current_map)
    python3 "$HERE/save_waypoint.py" "$1" "$(waypoints_file "$name")" && echo "$name" > "$LAST_WP_FILE" \
        && commit "waypoint $1 ($name)" ;;
*)
    sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
