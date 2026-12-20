#!/usr/bin/env python3
"""Helpers for launch_gate5_sim.sh and launch_gate5_real.sh (gate 5: same launch, sim
and hardware). Not meant to be run on its own.

    gate5_tools.py urdf-compare SIM.urdf REAL.urdf OUT_DIR
        Compare the URDF the running twin loaded with the vehicle's. Gate 5 says they
        differ only in the ros2_control hardware plugin; every difference is put in one
        of three bins: inside <ros2_control>/<hardware>, inside <gazebo>, or anywhere
        else. Writes urdf_compare.txt and urdf_compare.json. Exit 0 when "anywhere
        else" is empty.

    gate5_tools.py compare SIM_DIR REAL_DIR
        Compare a vehicle snapshot (launch_gate5_real.sh) with a twin snapshot
        (launch_gate5_sim.sh): controllers, hardware interfaces and components,
        controller parameters, the running URDFs, nodes and topics. Writes compare.md
        (results, ready for summary.md and the report) and compare.json into REAL_DIR.
        Exit 0 PASS, 1 FAIL, 2 REVIEW (only nodes without a known reason).

    gate5_tools.py drive-check OUT.json
        Drive the twin through the teleop chain the vehicle uses: synthetic F710 /joy
        -> teleop_twist_joy -> twist_mux -> ackermann_steering_controller, and read
        /ackermann_steering_controller/odometry. Phases: deadman released (nothing may
        move), LB + left stick forward (must move), LB + forward + right stick (must
        turn), stick still forward but LB released (must stop). Exit 0 on pass.
"""

import json
import math
import re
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
        f.write(f"twin:    {sim_path} ({result['elements_sim']} elements)\n")
        f.write(f"vehicle: {real_path} ({result['elements_real']} elements)\n\n")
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


# -- compare (vehicle snapshot vs twin snapshot) -----------------------------------
# Above the hardware-plugin line (ADR-SW4, real.launch.py docstring): must run on both.
ABOVE_LINE = ["/controller_manager", "/ackermann_steering_controller",
              "/joint_state_broadcaster", "/robot_state_publisher", "/twist_mux"]
# Below the line, so on one side only, and why.
REAL_ONLY_REASON = {
    "/mitt_hardware": "ros2_control 하드웨어 플러그인(mitt_hardware/MittSystem)이 만드는 노드. "
                      "바뀌는 플러그인 그 자체",
    "/mitt_teensy": "Teensy 펌웨어의 micro-ROS 노드 (twin에선 Gazebo가 차 역할)",
    "/micro_ros_agent": "Teensy와 ROS를 잇는 agent",
    "/marker_steering": "vehicle 3 펌웨어가 각도 대신 effort를 받아서 Teensy의 각도 루프를 "
                        "노트북으로 옮긴 것. 플러그인 아래 층이라 twin엔 필요 없음",
    "/rplidar": "LiDAR 드라이버 (twin은 ros_gz_bridge가 /scan을 냄)",
    "/scan_range_fix": "LiDAR 펌웨어의 range_max 오류·빔 수 변동 보정 릴레이 (twin 불필요)",
    "/aruco_detector": "조향각 측정용 ArUco 검출 (marker_steering 입력)",
    "/camera/camera": "RealSense D455 드라이버 (ArUco 입력)",
    "/rviz2": "시각화 (주행과 무관)",
}
SIM_ONLY_REASON = {
    "/gz_ros2_control": "Gazebo 쪽 ros2_control 플러그인. 바뀌는 플러그인 그 자체",
    "/ros_gz_bridge": "Gazebo 센서·/clock을 ROS로 잇는 다리 (실차는 드라이버들이 대신)",
}


LOG_LINE = re.compile(r"^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]")


def _norm(path):
    """Non-empty lines, whitespace collapsed, ros2cli log lines dropped."""
    try:
        with open(path) as f:
            return [" ".join(l.split()) for l in f if l.strip() and not LOG_LINE.match(l.strip())]
    except FileNotFoundError:
        return None


# Controller parameters that differ by design, and why.
EXPECTED_PARAM_DIFF = [
    (lambda k: k == "use_sim_time", "use_sim_time (twin은 sim 시계)"),
    (lambda k: k.startswith("qos_overrides./clock."), "/clock 구독 QoS (sim 시계일 때만 생김)"),
    (lambda k: k == "robot_description", "robot_description (URDF는 아래 URDF 항목에서 비교)"),
]


def _expected_param(k):
    for test, why in EXPECTED_PARAM_DIFF:
        if test(k):
            return why
    return None


def _flatten(d, prefix=""):
    out = {}
    if isinstance(d, dict):
        for k, v in d.items():
            out.update(_flatten(v, f"{prefix}.{k}" if prefix else str(k)))
    else:
        out[prefix] = d
    return out


def _params(path):
    import yaml
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except (FileNotFoundError, yaml.YAMLError):
        return None
    node = next(iter(data.values()), {}) if data else {}
    return _flatten(node.get("ros__parameters", node))


def _first(path, key):
    for line in _norm(path) or []:
        if line.startswith(key):
            return line[len(key):].strip()
    return "?"


def compare(sim_dir, real_dir):
    from pathlib import Path
    sim, real = Path(sim_dir), Path(real_dir)
    rows, details = [], {}
    worst = 0     # 0 pass, 2 review, 1 fail

    def check(name, ok, detail, evidence, review_only=False):
        nonlocal worst
        verdict = "PASS" if ok else ("REVIEW" if review_only else "FAIL")
        if not ok:
            worst = 1 if not review_only else (worst or 2)
        rows.append((name, verdict, detail, evidence))

    def same_lines(fname, drop=()):
        s, r = _norm(sim / fname), _norm(real / fname)
        if s is None or r is None:
            return False, "한쪽 파일 없음"
        s = [l for l in s if not l.startswith(drop)]
        r = [l for l in r if not l.startswith(drop)]
        if sorted(s) == sorted(r):
            return True, f"{len(r)}줄 같음"
        only_s = sorted(set(s) - set(r))
        only_r = sorted(set(r) - set(s))
        return False, ("twin만: " + "; ".join(only_s[:6]) + " / 실차만: " + "; ".join(only_r[:6]))

    ok, d = same_lines("controllers.txt")
    check("컨트롤러 (이름, 타입, 상태)", ok, d, "controllers.txt")
    ok, d = same_lines("hardware_interfaces.txt")
    check("하드웨어 인터페이스 (command/state, claimed)", ok, d, "hardware_interfaces.txt")
    ok, d = same_lines("hardware_components.txt", drop=("type:", "plugin name:"))
    check("하드웨어 컴포넌트 (이름, 상태, 인터페이스)", ok, d, "hardware_components.txt")

    ps, pr = _params(sim / "controller_params.yaml"), _params(real / "controller_params.yaml")
    if ps is None or pr is None:
        check("컨트롤러 파라미터 (ackermann_steering_controller)", False, "한쪽 덤프 없음",
              "controller_params.yaml")
    else:
        keys = sorted(set(ps) | set(pr))
        diff = [k for k in keys if ps.get(k) != pr.get(k)]
        expected = sorted({_expected_param(k) for k in diff if _expected_param(k)})
        other = [k for k in diff if not _expected_param(k)]

        def short(v):
            v = str(v)
            return v if len(v) <= 40 else v[:37] + "..."
        details["param_diff"] = {k: {"twin": short(ps.get(k)), "vehicle": short(pr.get(k)),
                                     "expected": _expected_param(k)} for k in diff}
        check("컨트롤러 파라미터 (ackermann_steering_controller)", not other,
              f"{len(keys)}개 중 다른 것: " + (", ".join(
                  f"{k} (twin {short(ps.get(k))}, 실차 {short(pr.get(k))})" for k in other) or
                  "없음") + (f"; 원래 다른 것: {', '.join(expected)}" if expected else ""),
              "controller_params.yaml")

    cs = [l for l in (_norm(sim / "controllers_file.yaml") or []) if not l.startswith("#")]
    cr = [l for l in (_norm(real / "controllers_file.yaml") or []) if not l.startswith("#")]
    check("컨트롤러 파일 (vehicle_config.controllers_for가 만든 것)", bool(cs) and cs == cr,
          "주석 빼고 같음" if cs and cs == cr else ("한쪽 없음" if not (cs and cr) else "내용 다름"),
          "controllers_file.yaml")

    u_rc = urdf_compare(str(sim / "robot_description_sim.urdf"),
                        str(real / "robot_description_real.urdf"), str(real))
    uj = json.load(open(real / "urdf_compare.json"))
    c = uj["counts"]
    check("URDF (둘 다 실행 중인 robot_description)", u_rc == 0,
          f"`<hardware>` 안 {c['hardware']['sim']}/{c['hardware']['real']}, `<gazebo>` "
          f"{c['gazebo']['sim']}/{c['gazebo']['real']}, 그 밖 {c['other']['sim']}/"
          f"{c['other']['real']} (twin만/실차만)", "urdf_compare.txt")
    plug = {s: [l.rsplit(" | ", 1)[-1] for l in uj["differences"]["hardware"][s]
                if "/hardware/plugin" in l] for s in ("sim", "real")}
    details["plugin"] = plug

    ns, nr = set(_norm(sim / "nodes.txt") or []), set(_norm(real / "nodes.txt") or [])
    missing = [(n, "twin" if n not in ns else "실차") for n in ABOVE_LINE if n not in ns or n not in nr]
    check("플러그인 위쪽 노드가 양쪽에 다 있음 (" + ", ".join(ABOVE_LINE) + ")", not missing,
          "모두 있음" if not missing else "빠짐: " + ", ".join(f"{n} ({s})" for n, s in missing),
          "nodes.txt")
    node_rows, unknown = [], []
    for n in sorted(nr - ns):
        why = REAL_ONLY_REASON.get(n)
        node_rows.append((n, "실차만", why or "설명 필요"))
        if not why:
            unknown.append(n)
    for n in sorted(ns - nr):
        why = SIM_ONLY_REASON.get(n)
        node_rows.append((n, "twin만", why or "설명 필요"))
        if not why:
            unknown.append(n)
    check("한쪽에만 있는 노드가 모두 플러그인 아래쪽", not unknown,
          "모두 이유 있음" if not unknown else "이유를 모르는 노드: " + ", ".join(unknown),
          "nodes.txt", review_only=True)
    ts = {l.split()[0] for l in _norm(sim / "topics.txt") or []}
    tr = {l.split()[0] for l in _norm(real / "topics.txt") or []}

    commit_sim = _first(sim / "env.txt", "git commit:")
    commit_real = _first(real / "env.txt", "git commit:")
    verdict = {0: "PASS", 1: "FAIL", 2: "REVIEW"}[worst]

    def repo_rel(p):
        full = str(p.resolve())
        return "docs/" + full.split("/docs/", 1)[1] if "/docs/" in full else full
    if worst == 1:
        measured = "Differs: " + "; ".join(r[0] for r in rows if r[1] == "FAIL")
    else:
        below = ", ".join(sorted(n.lstrip("/") for n in nr - ns if n not in unknown))
        measured = (f"Controllers, hardware interfaces and controller parameters identical "
                    f"(use_sim_time aside); URDF differs only in the ros2_control hardware "
                    f"plugin ({' vs '.join(plug['sim'] + plug['real'])}) and the twin's "
                    f"`<gazebo>` block; vehicle-only nodes, all below the plugin: {below}")
        if unknown:
            measured += f"; unexplained one-side nodes: {', '.join(unknown)}"
    report = ("| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |\n"
              "|---|---|---|---|---|---|\n"
              f"| Same launch, sim and hardware | plugin only | {verdict}: {measured} | "
              f"1 snapshot each side | real.launch.py vehicle:=3 (commit {commit_real.split()[0]}) "
              f"and sim.launch.py vehicle:=3 headless (commit {commit_sim.split()[0]}); node, topic and "
              f"ros2_control listings, controller parameters and the running robot_description "
              f"compared | `{repo_rel(real)}/`, `{repo_rel(sim)}/` |")
    md = [f"## 판정: **{verdict}**", "",
          f"- 비교 대상 twin: `{repo_rel(sim)}/` (커밋 {commit_sim})",
          f"- 실차: 이 폴더 (커밋 {commit_real})"]
    if commit_sim.split()[0] != commit_real.split()[0]:
        md.append(f"- 주의: 두 기록의 커밋이 다름. \"같은 커밋\"이라고 쓰려면 실차와 같은 "
                  f"커밋에서 launch_gate5_sim.sh를 다시 돌리고 이 비교를 다시 하세요")
    md += ["", "| 항목 | 판정 | 내용 | 근거 파일 |", "|---|---|---|---|"]
    md += [f"| {a} | {b} | {c_} | [{e}]({e}) |" for a, b, c_, e in rows]
    md += ["", "### 한쪽에만 있는 노드", "", "| 노드 | 어느 쪽 | 이유 |", "|---|---|---|"]
    md += [f"| `{n}` | {s} | {w} |" for n, s, w in node_rows] or ["| (없음) | | |"]
    md += ["", "### 한쪽에만 있는 토픽 (참고)", "", "```",
           "실차만: " + (" ".join(sorted(tr - ts)) or "-"),
           "twin만: " + (" ".join(sorted(ts - tr)) or "-"), "```",
           "", "## 보고서 행 (vehicle3.md 3절)", "", report, ""]
    with open(real / "compare.md", "w") as f:
        f.write("\n".join(md))
    with open(real / "compare.json", "w") as f:
        json.dump({"verdict": verdict, "sim_dir": str(sim), "checks": [
            {"check": a, "verdict": b, "detail": c_, "evidence": e} for a, b, c_, e in rows],
            "nodes_one_side": [{"node": n, "side": s, "reason": w} for n, s, w in node_rows],
            "topics_vehicle_only": sorted(tr - ts), "topics_twin_only": sorted(ts - tr),
            "commit_sim": commit_sim, "commit_vehicle": commit_real, "measured": measured,
            **details}, f, indent=2, ensure_ascii=False)
    for a, b, c_, _ in rows:
        print(f"  [{b:6s}] {a}: {c_}")
    return worst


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
    if len(sys.argv) == 4 and sys.argv[1] == "compare":
        sys.exit(compare(*sys.argv[2:]))
    if len(sys.argv) == 3 and sys.argv[1] == "drive-check":
        sys.exit(drive_check(sys.argv[2]))
    print(__doc__)
    sys.exit(2)
