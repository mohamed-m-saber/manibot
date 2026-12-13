#!/usr/bin/env python3
"""Save the robot's current pose on the map as a named waypoint.

    save_waypoint.py NAME WAYPOINTS_FILE      (normally via: robot waypoints / robot savewp NAME)
    save_waypoint.py --list WAYPOINTS_FILE

Reads the map -> base_link transform (AMCL must be running and localized) and
writes it into WAYPOINTS_FILE in the named format used by waypoint_nav.py:

    waypoints:
      loading_area: {x: .., y: .., qx: 0.0, qy: 0.0, qz: .., qw: ..}
      red: {...}
"""
import math
import os
import shutil
import sys
import time

import yaml

NAMES = ['loading_area', 'red', 'green', 'blue']
LIST_ORDER = NAMES


def load(path):
    if not os.path.exists(path):
        return {}
    data = yaml.safe_load(open(path)) or {}
    wps = data.get('waypoints') or {}
    if isinstance(wps, list):                                  # old format
        wps = {LIST_ORDER[i]: wp for i, wp in enumerate(wps) if i < len(LIST_ORDER)}
    return wps


def show(path):
    wps = load(path)
    print(f"Waypoints in {path}:")
    for n in NAMES + [k for k in wps if k not in NAMES]:
        if n in wps:
            w = wps[n]; yaw = math.degrees(2 * math.atan2(w['qz'], w['qw']))
            print(f"  {n:13s} x={w['x']:+.3f}  y={w['y']:+.3f}  heading={yaw:+.0f}°")
        else:
            print(f"  {n:13s} — not recorded")


def current_pose(timeout_s=5.0, still_s=1.5, max_wait_s=60.0):
    """map -> base_link pose, taken once the robot has been still for still_s
    (moved < 1 cm and < 1 deg), so typing the name while it still drives to
    the goal saves the spot where it stops, not a point on the way."""
    import rclpy
    from rclpy.node import Node
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = Node('save_waypoint')
    buf = Buffer(); TransformListener(buf, node)

    def read():
        try:
            tf = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, 2 * math.atan2(q.z, q.w), q.z, q.w

    t_end = time.time() + timeout_s
    pose = None
    while time.time() < t_end and pose is None:
        rclpy.spin_once(node, timeout_sec=0.1); pose = read()
    if pose is None:
        node.destroy_node(); rclpy.shutdown()
        sys.exit("❌ No map -> base_link transform. Is navigation running and the start pose set in RViz?")

    ref, ref_t, told, t0 = pose, time.time(), False, time.time()
    while time.time() - ref_t < still_s:
        rclpy.spin_once(node, timeout_sec=0.1)
        p = read() or ref
        dyaw = abs((p[2] - ref[2] + math.pi) % (2 * math.pi) - math.pi)
        if math.hypot(p[0] - ref[0], p[1] - ref[1]) > 0.01 or dyaw > math.radians(1.0):
            ref, ref_t = p, time.time()                      # still moving: restart the still timer
            if not told:
                print("⏳ Robot is still moving — saving when it stops...", flush=True); told = True
        if time.time() - t0 > max_wait_s:
            node.destroy_node(); rclpy.shutdown()
            sys.exit(f"❌ Robot did not stop within {max_wait_s:.0f}s — nothing saved.")
    pose = ref
    node.destroy_node(); rclpy.shutdown()
    return {'x': round(pose[0], 4), 'y': round(pose[1], 4), 'qx': 0.0, 'qy': 0.0,
            'qz': round(pose[3], 6), 'qw': round(pose[4], 6)}


def main():
    if len(sys.argv) == 3 and sys.argv[1] == '--list':
        show(sys.argv[2]); return
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    name, path = sys.argv[1], sys.argv[2]
    if name not in NAMES:
        print(f"⚠️ '{name}' is not one of {', '.join(NAMES)} — saving it anyway.")
    wps = load(path)
    wps[name] = current_pose()
    if os.path.exists(path):
        shutil.copy(path, path + '.bak')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump({'waypoints': wps}, f, default_flow_style=None, sort_keys=False)
    w = wps[name]
    print(f"✅ {name}: x={w['x']:+.3f} y={w['y']:+.3f} heading="
          f"{math.degrees(2 * math.atan2(w['qz'], w['qw'])):+.0f}°  → {path}")


if __name__ == '__main__':
    main()
