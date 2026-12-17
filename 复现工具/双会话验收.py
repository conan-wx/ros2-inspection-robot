"""在同一 DDS 域并行跑两组 ROS 2 巡检，核对话题端点、状态和缺失导航器负例。"""

import argparse
import csv
import json
import os
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

SPACES = ("/inspection/alpha", "/inspection/beta")
ROLES = {
    "odom": ("world", "navigator"),
    "scan": ("world", "navigator"),
    "cmd_vel": ("navigator", "world"),
    "mission_status": ("navigator", "world"),
}


def publish_signup(info):
    return (info.node_namespace, info.node_name)


class Audit(Node):
    def __init__(self):
        super().__init__("mission_audit", namespace="/inspection_verification")
        self.messages = {s: {} for s in SPACES}
        for s in SPACES:
            self.create_subscription(
                String,
                s + "/mission_status",
                lambda m, ns=s: self.receive(ns, m),
                20,
            )

    def receive(self, ns, msg):
        m = json.loads(msg.data)
        self.messages[ns][m["stamp_ns"]] = m["state"]

    def present(self):
        """Only keep target-space world & navigator nodes."""
        return sorted(
            (s, n)
            for n, s in self.get_node_names_and_namespaces()
            if s in SPACES and n in ("world", "navigator")
        )

    def snapshot(self):
        snapshot = {}
        observer = (self.get_namespace(), self.get_name())
        for s in SPACES:
            snapshot[s] = {}
            for k in ROLES:
                ps = sorted(
                    publish_signup(i)
                    for i in self.get_publishers_info_by_topic(s + "/" + k)
                )
                ss = sorted(
                    publish_signup(i)
                    for i in self.get_subscriptions_info_by_topic(s + "/" + k)
                )
                snapshot[s][k] = {
                    "发布端": ps,
                    "订阅端": [i for i in ss if i != observer],
                }
        return snapshot


def expected_graph(fault):
    result = {}
    for s in SPACES:
        missing = fault and s == SPACES[1]
        result[s] = {
            k: {
                "发布端": [] if missing and p == "navigator" else [(s, p)],
                "订阅端": [] if missing and n == "navigator" else [(s, n)],
            }
            for k, (p, n) in ROLES.items()
        }
    return result


def start(ns, case, output, log, world_only=False):
    if world_only:
        cmd = [
            "ros2",
            "run",
            "inspection_patrol",
            "world",
            "--ros-args",
            "-r",
            "__ns:=" + ns,
            "-p",
            "case:=" + case,
            "-p",
            "output:=" + str(output),
            "-p",
            "feedback_deadline:=4.0",
            "-p",
            "wall_period:=0.036",
        ]
    else:
        cmd = [
            "ros2",
            "launch",
            "inspection_patrol",
            "patrol.launch.py",
            "namespace:=" + ns,
            "case:=" + case,
            "output:=" + str(output),
            "wall_period:=0.036",
        ]
    return subprocess.Popen(
        cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
    )


def run_pair(audit, out, fault):
    folder = out / ("缺失导航器" if fault else "正常并行")
    folder.mkdir(parents=True, exist_ok=False)
    audit.messages = {s: {} for s in SPACES}
    events = []
    peak = 0
    seen_graph = None
    want = expected_graph(fault)
    started = time.monotonic()
    for _ in range(6):
        rclpy.spin_once(audit, timeout_sec=0.05)
    if audit.present():
        raise RuntimeError("目标命名空间已有同名节点；使用未占用的 DDS 域")
    with (folder / "甲日志.txt").open("w") as a, (folder / "乙日志.txt").open("w") as b:
        jobs = [start(SPACES[0], "crossing", folder / "甲", a)]
        try:
            jobs.append(start(SPACES[1], "blocked", folder / "乙", b, world_only=fault))
            while any(j.poll() is None for j in jobs):
                rclpy.spin_once(audit, timeout_sec=0.035)
                t = time.monotonic() - started
                if t > 80:
                    raise TimeoutError("双会话未在 80 秒内退出")
                present = audit.present()
                if len(present) > peak:
                    peak = len(present)
                    events.append({"墙钟秒": round(t, 3), "节点": present})
                if len(present) == (3 if fault else 4) and seen_graph is None:
                    current = audit.snapshot()
                    if current == want:
                        seen_graph = current
        finally:
            import signal

            for p in jobs:
                if p.poll() is not None:
                    continue
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError:
                    continue
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(p.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    p.wait()
    if seen_graph is None:
        raise AssertionError(f"未在共同运行期间捕获匹配的发布与订阅端：{folder}")
    assert peak == (3 if fault else 4)
    expected = [
        ("complete", 4, 52.7, 0.26, 528),
        ("feedback_timeout", 0, 0.0, 0.76, 1)
        if fault
        else ("blocked", 0, 13.1, 0.406, 132),
    ]
    expected_exits = [0, 1 if fault else 0]
    result = []
    for i, leaf in enumerate(("甲", "乙")):
        p = folder / leaf
        metrics = json.loads((p / "指标.json").read_text(encoding="utf8"))
        assert jobs[i].returncode == expected_exits[i]
        summary = (
            metrics["status"],
            metrics["waypoints_reached"],
            metrics["duration_s"],
            metrics["min_clearance_m"],
            metrics["steps"],
        )
        assert summary == expected[i], summary
        with (p / "轨迹.csv").open(encoding="utf8") as f:
            trace = list(csv.DictReader(f))
        assert len(trace) == summary[-1] and trace[-1]["state"] == summary[0]
        assert float(trace[-1]["v"]) == float(trace[-1]["w"]) == 0.0
        received = audit.messages[SPACES[i]]
        if fault and i == 1:
            assert (
                not received
                and metrics["distance_m"] == 0.0
                and metrics["last_valid_step"] == -1
            )
            assert metrics["held_pose"] == [1.0, 1.0, 0.0]
        else:
            assert len(received) >= 3 and "feedback_timeout" not in received.values()
        result.append(
            {
                "命名空间": SPACES[i],
                "进程退出码": jobs[i].returncode,
                "观察到的状态时间戳数": len(received),
                "指标": metrics,
            }
        )
    return {
        "同域最大同时节点数": peak,
        "节点发现记录": events,
        "话题端点": seen_graph,
        "会话": result,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    if os.environ.get("ROS_DISTRO") != "humble":
        raise SystemExit("请先加载 ROS 2 Humble")
    rclpy.init(args=[])
    audit = Audit()
    try:
        data = {
            "ROS发行版": os.environ["ROS_DISTRO"],
            "DDS域": int(os.environ.get("ROS_DOMAIN_ID", "0")),
            "正常并行": run_pair(audit, out, False),
            "缺失导航器": run_pair(audit, out, True),
        }
        (out / "验收.json").write_text(
            json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf8"
        )
        print("正常并行与缺失导航器负例均通过。")
    finally:
        audit.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
