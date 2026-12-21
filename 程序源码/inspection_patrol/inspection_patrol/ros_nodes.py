"""时间戳配对的仿真时钟：动力学和导航各在独立 ROS 2 进程。"""

import csv, json, math, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from . import 定向 as heading
from .transport import ScanOffers, Trace
from .core import (
    load_scene, nav_map,
    DT,
    fields,
    RANGES, WALK_CASES,
    TERMINAL,
    Controller,
    advance,
    world_gap,
    dist,
    world_obstacles,
    world_scan,
)


def ros_time(msg, k):
    ns = int(round(k * DT * 1e9))
    msg.sec = ns // 10**9
    msg.nanosec = ns % 10**9


def key(msg):
    return int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)


class Navigator(Node):
    def __init__(self):
        super().__init__("navigator")
        self.map_id = self.declare_parameter("map_id", "warehouse").value
        self.heading_check = self.declare_parameter("heading_check", False).value
        self.c = Controller(nav_map(load_scene(self.map_id)), self.declare_parameter("replan_on_block", False).value,
                            self.declare_parameter("max_replans", 1).value, self.declare_parameter("clear_frames", 1).value,
                            self.declare_parameter("record_release", False).value, self.heading_check)
        self.trace = None
        enabled = self.declare_parameter("trace_transport", False).value
        folder = self.declare_parameter("trace_output", "/tmp/inspection-run").value
        if enabled:
            self.trace = Trace(folder, "导航.csv")
        self.oo = {}
        self.ss = {}
        self.last = -1
        self.cached = None
        self.cmd = self.create_publisher(TwistStamped, "cmd_vel", 5)
        self.status = self.create_publisher(String, "mission_status", 5)
        self.create_subscription(Odometry, "odom", lambda m: self.add(m, self.oo), 5)
        self.create_subscription(LaserScan, "scan", lambda m: self.add(m, self.ss), 5)

    def add(self, m, d):
        k = key(m)
        channel = "odom" if d is self.oo else "scan"
        if self.trace:
            relation = "old" if k < self.last else "cached" if self.cached and k == self.last else "pending"
            self.trace.add(channel+"_arrival", round(k/(DT*1e9)), k, detail=relation)
        if k < self.last:
            return
        if k == self.last and self.cached:
            self.cmd.publish(self.cached[0])
            self.status.publish(self.cached[1])
            return
        d[k] = m
        if len(d) > 4:
            d.pop(min(d))
        if k not in self.oo or k not in self.ss:
            return
        od, ls = self.oo.pop(k), self.ss.pop(k)
        p = od.pose.pose
        if len(ls.ranges) != len(RANGES) or any(
            not math.isfinite(r) or r < 0 for r in ls.ranges
        ):
            self.get_logger().error("扫描无效，停止本次巡检")
            self.c.state = "blocked"
        way = self.c.wp
        v, w = self.c.step(
            k * 1e-9,
            (
                p.position.x,
                p.position.y,
                2 * math.atan2(p.orientation.z, p.orientation.w),
            ),
            ls.ranges,
        )
        cmd = TwistStamped()
        cmd.header.stamp = od.header.stamp
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = v
        cmd.twist.angular.z = w
        msg = String()
        msg.data = json.dumps(
            {
                "stamp_ns": k,
                "state": self.c.state,
                "waypoint": min(way + 1, len(self.c.sc["waypoints"])),
                "arrivals": self.c.arrivals,
                **({"qualified_s": self.c.heading_s} if self.heading_check else {}),
                **({"replans": self.c.replanner.events} if self.c.replanner is not None else {}),
                "wait_s": round(self.c.wait_steps * DT, 3),
                **({"observation": self.c.observation, "release_frames": self.c.gate.frames,
                    "release_events": self.c.gate.events} if self.c.record_release else {}),
            }
        )
        if self.trace:
            self.trace.add("controller_step", round(k/(DT*1e9)), k, v=v,w=w,
                           paired_clear_count=self.c.observation[1] if self.c.record_release else "")
        self.cached = cmd, msg
        self.last = k
        self.cmd.publish(cmd)
        self.status.publish(msg)


class World(Node):
    def __init__(self):
        super().__init__("world")
        self.map_id = self.declare_parameter("map_id", "warehouse").value
        self.scene = load_scene(self.map_id)
        self.case = self.declare_parameter("case", "crossing").value
        if self.case not in {"crossing", "empty", "blocked", "double", *WALK_CASES}:
            raise ValueError("未知工况")
        self.out = Path(self.declare_parameter("output", "/tmp/inspection-run").value)
        self.out.mkdir(parents=True, exist_ok=True)
        self.record_heading = self.declare_parameter("record_heading",False).value
        self.lock_first = self.declare_parameter("lock_first_turn",False).value
        if self.record_heading and "inspection_headings_deg" not in self.scene:
            raise ValueError("本地图未配置航向记录")
        self.heading_rows = []
        self.period = float(self.declare_parameter("wall_period", 0.10).value)
        if not 0.001 <= self.period <= 1.0:
            raise ValueError("wall_period 须在 0.001 与 1 秒之间")
        self.drop_after = int(self.declare_parameter("drop_scan_at_step", -1).value)
        target = self.declare_parameter("hold_scan_step", -1).value
        hold = self.declare_parameter("hold_scan_offers", 0).value
        extra = self.declare_parameter("repeat_release", False).value
        if target >= 0 and self.drop_after >= 0:
            raise ValueError("有界暂扣和永久缺测不能同时指定")
        self.offers = ScanOffers(target, hold, extra)
        self.trace = Trace(self.out, "传输.csv") if self.declare_parameter("trace_transport",False).value else None
        self.paired_step = -1
        self.timeout_s = float(self.declare_parameter("feedback_deadline", 20.0).value)
        if self.timeout_s <= 0 or self.drop_after < -1:
            raise ValueError("反馈时限应大于零；丢帧步号应为 -1 或非负值")
        self.k = 0
        self.p = tuple(self.scene["start"])
        self.prev = (0.0, 0.0)
        self.ack = None
        self.info = None
        self.last_paired_info = None
        self.done = False
        self.length = 0.0
        self.ming = math.inf
        self.rows = []
        self.status = "running"
        self.last_feedback = time.monotonic()
        self.od = self.create_publisher(Odometry, "odom", 5)
        self.ls = self.create_publisher(LaserScan, "scan", 5)
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 5)
        self.create_subscription(String, "mission_status", self.on_info, 5)
        self.timer = self.create_timer(self.period, self.tick)

    def record(self, event, stamp=None, **kw):
        if not self.trace:
            return
        stamp = round(self.k*DT*1e9) if stamp is None else stamp
        previous = (self.last_paired_info or {}).get("observation")
        self.trace.add(event,self.k,stamp,x=round(self.p[0],7),y=round(self.p[1],7),yaw=round(self.p[2],7),
                       cmd_match=int(self.ack is not None),status_match=int(self.info is not None),
                       last_clear_count=previous[1] if previous else "", last_paired_step=self.paired_step,**kw)

    def on_cmd(self, m):
        if key(m) == round(self.k * DT * 1e9):
            self.ack = m.twist
        self.record("cmd_arrival",key(m),v=m.twist.linear.x, w=m.twist.angular.z)

    def on_info(self, m):
        msg = json.loads(m.data)
        if msg["stamp_ns"] == round(self.k * DT * 1e9):
            self.info = msg
        self.record("status_arrival",msg["stamp_ns"])

    def tick(self):
        t = self.k * DT
        obs = world_obstacles(t, self.case, self.scene)
        g = world_gap(*self.p[:2], obs, self.scene)
        if self.ack is not None and self.info is not None:
            obs_record = self.info.get("observation")
            self.record("apply",paired_clear_count=obs_record[1] if obs_record else "",
                        v=self.ack.linear.x,w=self.ack.angular.z)
            self.last_paired_info = self.info
            self.paired_step = self.k
            self.last_feedback = time.monotonic()
            self.ming = min(self.ming, g)
            v, w = self.ack.linear.x, self.ack.angular.z
            state = self.info["state"]
            if not (
                math.isfinite(v)
                and math.isfinite(w)
                and 0 <= v <= 0.62001
                and abs(w) <= 1.35001
            ):
                v = w = 0.0
                state = "invalid_command"
            if g < 0 or self.k >= 1200:
                v = w = 0.0
                state = "collision" if g < 0 else "timeout"
            wp = self.info["waypoint"]
            w_applied = heading.applied_turn(self.lock_first,wp,self.p,self.scene["waypoints"][wp-1],w)
            if self.record_heading:
                signed = any(n == wp and ts == round(t,3) for n,ts,_ in self.info["arrivals"])
                self.heading_rows.append(heading.frame(t,wp,self.p,self.scene,self.info.get("qualified_s",""),
                    signed,self.ack.linear.x,self.ack.angular.z,v,w_applied,state))
            w = w_applied
            self.rows.append(
                [
                    round(t, 3),
                    *[round(i, 7) for i in self.p],
                    round(v, 6),
                    round(w, 6),
                    *[round(i, 6) for i in obs[0]],
                    round(g, 6),
                    self.info["waypoint"],
                    state,
                    *[round(z, 6) for ob in obs[1:] for z in ob],
                    *(self.info["observation"] if self.case in WALK_CASES else []),
                ]
            )
            if state in TERMINAL or state == "invalid_command":
                self.finish(state)
                return
            nxt = advance(self.p, v, w)
            self.length += dist(self.p, nxt)
            self.p = nxt
            self.prev = v, w
            self.k += 1
            self.info = self.ack = None
            t = self.k * DT
            obs = world_obstacles(t, self.case, self.scene)
        elif time.monotonic() - self.last_feedback > self.timeout_s:
            self.record("timeout")
            self.rows.append(
                [
                    round(t, 3),
                    *[round(i, 7) for i in self.p],
                    0.0,
                    0.0,
                    *[round(i, 6) for i in obs[0]],
                    round(g, 6),
                    min(len(self.scene["waypoints"]), self.rows[-1][9] if self.rows else 1),
                    "feedback_timeout",
                    *[round(z, 6) for ob in obs[1:] for z in ob],
                    *([-1, 0, "no_feedback"] if self.case in WALK_CASES else []),
                ]
            )
            self.ming = min(self.ming, g)
            self.finish("feedback_timeout")
            return
        # 没有同一时刻的完整反馈时只重发传感器，不推进位姿。
        od = Odometry()
        ros_time(od.header.stamp, self.k)
        od.header.frame_id = "map"
        od.child_frame_id = "base_link"
        od.pose.pose.position.x = self.p[0]
        od.pose.pose.position.y = self.p[1]
        od.pose.pose.orientation.z = math.sin(self.p[2] / 2)
        od.pose.pose.orientation.w = math.cos(self.p[2] / 2)
        od.twist.twist.linear.x, od.twist.twist.angular.z = self.prev
        ls = LaserScan()
        ls.header.stamp = od.header.stamp
        ls.header.frame_id = "laser"
        ls.angle_min = RANGES[0]
        ls.angle_max = RANGES[-1]
        ls.angle_increment = math.pi / 60
        ls.range_min = 0.0
        ls.range_max = 8.0
        ls.scan_time = DT
        ls.ranges = world_scan(self.p, obs, self.scene)
        self.od.publish(od)
        attempt, copies, reason = self.offers.offer(self.k,self.drop_after)
        self.record("offer",offer=attempt,detail=reason)
        for i in range(copies):
            self.ls.publish(ls)
            self.record("scan_published",offer=attempt,detail="extra_copy" if i else "first_copy")

    def finish(self, state):
        self.timer.cancel()
        self.done = True
        self.status = state
        # 当前拍可能只有速度或只有状态。超时只归档最后真正配对的那一拍。
        info = (self.last_paired_info if state == "feedback_timeout" else self.info) or {"arrivals": [], "wait_s": 0.0}
        with (self.out / "轨迹.csv").open("w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f, lineterminator="\n")
            wr.writerow(fields(self.case))
            wr.writerows(self.rows)
        if self.record_heading:
            heading.save(self.out/"航向.csv", self.heading_rows)
        data = {
            "case": self.case,
            "status": state,
            "runtime": "ROS 2 Humble / rclpy",
            "steps": len(self.rows),
            "duration_s": round(self.k * DT, 3),
            "distance_m": round(self.length, 5),
            "min_clearance_m": None if math.isinf(self.ming) else round(self.ming, 5),
            "sample_dt_s": DT,
            "wait_s": info["wait_s"],
            "waypoints_reached": len(info["arrivals"]),
            "inspections": [
                {"id": i, "time_s": t, "position_error_m": d}
                for i, t, d in info["arrivals"]
            ],
        }
        if "release_frames" in info and (self.case in WALK_CASES or info["release_frames"] != 1):
            data["release_frames"] = info["release_frames"]
            data["release_events"] = info["release_events"]
        if "replans" in info:
            data["replans"] = info["replans"]
        if self.map_id != "warehouse":
            data["map"] = self.map_id
        if state == "feedback_timeout":
            data["feedback_deadline_s"] = self.timeout_s
            data["time_without_feedback_wall_s"] = round(
                time.monotonic() - self.last_feedback, 3
            )
            data["last_valid_step"] = self.k - 1
            data["held_pose"] = [round(v, 7) for v in self.p]
        (self.out / "指标.json").write_text(
            json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        self.get_logger().info(f"{state}: {len(self.rows)} 帧 → {self.out}")


def world_main():
    rclpy.init()
    node = World()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        if node.trace:
            node.trace.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.status not in {"complete", "blocked"}:
        raise SystemExit(1)


def navigator_main():
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.trace:
            node.trace.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
