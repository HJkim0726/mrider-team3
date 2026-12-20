#!/usr/bin/env python3
"""Helpers for launch_gate5_sim.sh (gate 5, twin side). Not meant to be run on its own.

    gate5_sim_tools.py urdf-compare SIM.urdf REAL.urdf OUT_DIR
        Compare the URDF the running twin loaded with the one real.launch.py would load
        (xacro sim:=false). Gate 5 says they differ only in the ros2_control hardware
        plugin; every difference is put in one of three bins: inside
        <ros2_control>/<hardware>, inside <gazebo>, or anywhere else. Writes
        urdf_compare.txt and urdf_compare.json. Exit 0 when "anywhere else" is empty.

    gate5_sim_tools.py drive-check OUT.json
        Drive the twin through the teleop chain the vehicle uses: synthetic F710 /joy
        -> teleop_twist_joy -> twist_mux -> ackermann_steering_controller, and read
        /ackermann_steering_controller/odometry. Phases: deadman released (nothing may
        move), LB + left stick forward (must move), LB + forward + right stick (must
        turn), stick still forward but LB released (must stop). Exit 0 on pass.
"""

import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from collections import Counter


# -- urdf-compare --------------------------------------------------------------
def _lines(root):
    """Every element as 'path | attributes | text'; the path names its ancestors."""
    out = []

    def walk(el, path):
        name = el.get("name")
        here = f"{path}/{el.tag}" + (f"[{name}]" if name else "")
        attrs = " ".join(f'{k}="{v}"' for k, v in sorted(el.attrib.items()) if k != "name")
        out.append(f"{here} | {attrs} | {(el.text or '').strip()}")
        for child in el:
            walk(child, here)
    walk(root, "")
    return out


def _bin(line):
    path = line.split(" | ", 1)[0]
    if "/gazebo" in path:
        return "gazebo"
    if "/ros2_control" in path and "/hardware" in path:
        return "hardware"
    return "other"


def urdf_compare(sim_path, real_path, out_dir):
    sim = Counter(_lines(ET.parse(sim_path).getroot()))
    real = Counter(_lines(ET.parse(real_path).getroot()))
    only_sim = sorted((sim - real).elements())
    only_real = sorted((real - sim).elements())
    bins = {"hardware": {"sim": [], "real": []}, "gazebo": {"sim": [], "real": []},
            "other": {"sim": [], "real": []}}
    for side, lines in (("sim", only_sim), ("real", only_real)):
        for line in lines:
            bins[_bin(line)][side].append(line)
    result = {
        "elements_sim": sum(sim.values()), "elements_real": sum(real.values()),
        "only_plugin_differs": not (bins["other"]["sim"] or bins["other"]["real"]),
        "counts": {b: {s: len(v) for s, v in d.items()} for b, d in bins.items()},
        "differences": bins,
    }
    with open(f"{out_dir}/urdf_compare.json", "w") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    with open(f"{out_dir}/urdf_compare.txt", "w") as f:
        f.write(f"twin (running robot_description): {result['elements_sim']} elements\n")
        f.write(f"vehicle (xacro sim:=false):        {result['elements_real']} elements\n\n")
        for b, title in (("hardware", "<ros2_control>/<hardware> (expected: the plugin)"),
                         ("gazebo", "<gazebo> (expected: twin only)"),
                         ("other", "ANYWHERE ELSE (gate 5: must be empty)")):
            f.write(f"== {title}\n")
            for side in ("sim", "real"):
                for line in bins[b][side]:
                    f.write(f"  only {side:4s}: {line}\n")
            if not (bins[b]["sim"] or bins[b]["real"]):
                f.write("  (none)\n")
            f.write("\n")
    c = result["counts"]
    print(f"hardware {c['hardware']['sim']}/{c['hardware']['real']}, "
          f"gazebo {c['gazebo']['sim']}/{c['gazebo']['real']}, "
          f"other {c['other']['sim']}/{c['other']['real']} (only twin / only vehicle)")
    return 0 if result["only_plugin_differs"] else 1


# -- drive-check ---------------------------------------------------------------
def drive_check(out_path):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Joy

    # teleop.launch.py defaults: LB = button 4 deadman, axis 1 speed, axis 3 steering.
    phases = [  # name, seconds, lb, speed axis, steer axis
        ("deadman released, stick at rest", 2.0, 0, 0.0, 0.0),
        ("LB + left stick forward", 3.0, 1, 1.0, 0.0),
        ("LB + forward + right stick left", 3.0, 1, 1.0, 1.0),
        ("stick forward, LB released", 3.0, 0, 1.0, 0.0),
    ]

    rclpy.init()
    node = Node("gate5_drive_check")
    pub = node.create_publisher(Joy, "/joy", 10)
    odom = {}

    def on_odom(msg):
        q = msg.pose.pose.orientation
        odom.update(t=time.time(), x=msg.pose.pose.position.x, y=msg.pose.pose.position.y,
                    yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                    v=msg.twist.twist.linear.x)
    node.create_subscription(Odometry, "/ackermann_steering_controller/odometry", on_odom, 10)

    deadline = time.time() + 30
    while not odom and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not odom:
        print("no /ackermann_steering_controller/odometry within 30 s")
        json.dump({"pass": False, "error": "no odometry"}, open(out_path, "w"), indent=2)
        return 1

    results = []
    for name, secs, lb, speed, steer in phases:
        start = dict(odom)
        end_t = time.time() + secs
        while time.time() < end_t:
            msg = Joy()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.axes = [0.0, speed, 0.0, steer, 0.0, 0.0, 0.0, 0.0]
            msg.buttons = [0, 0, 0, 0, lb, 0, 0, 0, 0, 0, 0]
            pub.publish(msg)
            t_next = time.time() + 0.05
            while time.time() < t_next:
                rclpy.spin_once(node, timeout_sec=0.01)
        end = dict(odom)
        dyaw = (end["yaw"] - start["yaw"] + math.pi) % (2 * math.pi) - math.pi
        results.append({"phase": name, "seconds": secs,
                        "moved_m": math.hypot(end["x"] - start["x"], end["y"] - start["y"]),
                        "turned_deg": math.degrees(dyaw), "speed_end_mps": end["v"]})
        print(f"  {name:34s} moved {results[-1]['moved_m']:6.3f} m, "
              f"turned {results[-1]['turned_deg']:+7.2f} deg, speed at end {end['v']:+.3f} m/s")
    node.destroy_node()
    rclpy.shutdown()

    checks = [
        ("nothing moves with the deadman released", results[0]["moved_m"] < 0.05),
        ("LB + stick drives forward (> 0.2 m)", results[1]["moved_m"] > 0.2),
        ("steering stick turns the car (> 5 deg)", abs(results[2]["turned_deg"]) > 5.0),
        ("releasing LB stops it (|speed| < 0.05 m/s at the end)",
         abs(results[3]["speed_end_mps"]) < 0.05),
    ]
    passed = all(ok for _, ok in checks)
    with open(out_path, "w") as f:
        json.dump({"pass": passed, "phases": results,
                   "checks": [{"check": c, "ok": ok} for c, ok in checks]}, f, indent=2)
    for c, ok in checks:
        print(f"  [{'PASS' if ok else 'FAIL'}] {c}")
    return 0 if passed else 1


if __name__ == "__main__":
    if len(sys.argv) == 5 and sys.argv[1] == "urdf-compare":
        sys.exit(urdf_compare(*sys.argv[2:]))
    if len(sys.argv) == 3 and sys.argv[1] == "drive-check":
        sys.exit(drive_check(sys.argv[2]))
    print(__doc__)
    sys.exit(2)
