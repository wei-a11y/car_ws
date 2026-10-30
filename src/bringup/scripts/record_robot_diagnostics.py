#!/usr/bin/env python3
import csv
import math
import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None


class Recorder(Node):
    def __init__(self):
        super().__init__("robot_diagnostics_recorder")

        self.declare_parameter("output_dir", "~/cars_ws/car_ws/logs")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("raw_cmd_topic", "/cmd_vel_raw")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("amcl_topic", "/amcl_pose")
        self.declare_parameter("plan_topic", "/plan")

        self.outdir = os.path.expanduser(
            self.get_parameter("output_dir").value
        )
        os.makedirs(self.outdir, exist_ok=True)

        tag = datetime.now().strftime("%Y%m%d_%H%M%S")
        prefix = os.path.join(self.outdir, f"robot_diagnostics_{tag}")
        self.csvpath = prefix + ".csv"
        self.agepng = prefix + "_message_age.png"
        self.velpng = prefix + "_velocity.png"
        self.angpng = prefix + "_angular_velocity.png"
        self.intpng = prefix + "_intervals.png"
        self.commpng = prefix + "_communication_delay.png"
        self.statcsv = prefix + "_communication_summary.csv"

        self.start_ns = self.get_clock().now().nanoseconds
        self.last = {}
        self.count = {}
        self.data = {}

        self.f = open(self.csvpath, "w", newline="", buffering=1)
        self.w = csv.writer(self.f)
        self.w.writerow([
            "elapsed_s", "topic", "header_stamp_s",
            "estimated_message_age_ms", "receive_interval_ms",
            "linear_x_mps", "angular_z_radps", "count", "detail"
        ])

        od = self.get_parameter("odom_topic").value
        cmd = self.get_parameter("cmd_topic").value
        raw = self.get_parameter("raw_cmd_topic").value
        scan = self.get_parameter("scan_topic").value
        amcl = self.get_parameter("amcl_topic").value
        plan = self.get_parameter("plan_topic").value

        self.create_subscription(
            Odometry, od, lambda m: self.odom(od, m), qos_profile_sensor_data
        )
        self.create_subscription(
            Twist, cmd, lambda m: self.twist(cmd, m), qos_profile_sensor_data
        )
        self.create_subscription(
            Twist, raw, lambda m: self.twist(raw, m), qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, scan,
            lambda m: self.header(
                scan, m, f"frame={m.header.frame_id};ranges={len(m.ranges)}"
            ),
            qos_profile_sensor_data
        )
        self.create_subscription(
            PoseWithCovarianceStamped, amcl,
            lambda m: self.header(amcl, m, f"frame={m.header.frame_id}"),
            qos_profile_sensor_data
        )
        self.create_subscription(
            Path, plan,
            lambda m: self.header(
                plan, m, f"frame={m.header.frame_id};points={len(m.poses)}"
            ),
            qos_profile_sensor_data
        )
        self.create_subscription(TFMessage, "/tf", self.tf, qos_profile_sensor_data)

        self.get_logger().info(f"CSV: {self.csvpath}")
        self.get_logger().info(
            "说明：Twist 没有 Header 时间戳，因此不能直接计算其端到端传输延迟。"
        )
        self.get_logger().info(
            "消息年龄 = 本机当前时钟 - 消息 Header 时间戳；需确认时间戳与本机时钟同步。"
        )
        if plt is None:
            self.get_logger().warning(
                "缺少 matplotlib：仍会记录 CSV，但不会生成图表。"
            )

    def elapsed(self):
        return (self.get_clock().now().nanoseconds - self.start_ns) / 1e9

    @staticmethod
    def stamp(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    def record(self, topic, stamp=None, v=None, w=None, detail=""):
        t = self.elapsed()
        prev = self.last.get(topic)
        interval = (t - prev) * 1000.0 if prev is not None else float("nan")
        self.last[topic] = t

        self.count[topic] = self.count.get(topic, 0) + 1
        now_s = self.get_clock().now().nanoseconds / 1e9
        age = (
            (now_s - stamp) * 1000.0
            if stamp is not None and stamp > 0
            else float("nan")
        )

        self.w.writerow([
            f"{t:.6f}",
            topic,
            f"{stamp:.9f}" if stamp is not None else "",
            f"{age:.3f}" if math.isfinite(age) else "",
            f"{interval:.3f}" if math.isfinite(interval) else "",
            v if v is not None else "",
            w if w is not None else "",
            self.count[topic],
            detail
        ])

        d = self.data.setdefault(
            topic, {"t": [], "age": [], "interval": [], "v": [], "w": []}
        )
        d["t"].append(t)
        d["age"].append(age)
        d["interval"].append(interval)
        d["v"].append(v if v is not None else float("nan"))
        d["w"].append(w if w is not None else float("nan"))

    def odom(self, topic, msg):
        p = msg.pose.pose.position
        tw = msg.twist.twist
        self.record(
            topic,
            self.stamp(msg.header),
            tw.linear.x,
            tw.angular.z,
            f"x={p.x:.3f};y={p.y:.3f};frame={msg.header.frame_id}"
        )

    def twist(self, topic, msg):
        self.record(
            topic, v=msg.linear.x, w=msg.angular.z,
            detail="Twist has no Header timestamp"
        )

    def header(self, topic, msg, detail):
        self.record(topic, self.stamp(msg.header), detail=detail)

    def tf(self, msg):
        detail = ";".join(
            f"{item.header.frame_id}->{item.child_frame_id}"
            for item in msg.transforms
        )
        self.record("/tf", detail=detail)

    @staticmethod
    def finite_values(values):
        return [x for x in values if math.isfinite(x)]

    def write_communication_summary(self):
        topics = [
            self.get_parameter("scan_topic").value,
            self.get_parameter("odom_topic").value,
            self.get_parameter("amcl_topic").value,
            self.get_parameter("plan_topic").value,
        ]

        with open(self.statcsv, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "topic", "message_count",
                "mean_receive_interval_ms", "p95_receive_interval_ms",
                "max_receive_interval_ms", "mean_estimated_age_ms",
                "p95_estimated_age_ms", "max_estimated_age_ms",
                "note"
            ])

            for topic in topics:
                d = self.data.get(topic)
                if not d:
                    writer.writerow([
                        topic, 0, "", "", "", "", "", "",
                        "No messages received during recording"
                    ])
                    continue

                intervals = self.finite_values(d["interval"])
                ages = self.finite_values(d["age"])

                def mean(xs):
                    return sum(xs) / len(xs) if xs else ""

                def percentile(xs, p):
                    if not xs:
                        return ""
                    ordered = sorted(xs)
                    index = max(0, min(len(ordered) - 1,
                                       math.ceil(p * len(ordered)) - 1))
                    return ordered[index]

                writer.writerow([
                    topic,
                    self.count.get(topic, 0),
                    f"{mean(intervals):.3f}" if intervals else "",
                    f"{percentile(intervals, 0.95):.3f}" if intervals else "",
                    f"{max(intervals):.3f}" if intervals else "",
                    f"{mean(ages):.3f}" if ages else "",
                    f"{percentile(ages, 0.95):.3f}" if ages else "",
                    f"{max(ages):.3f}" if ages else "",
                    "Age is only meaningful if message and local clocks are synchronized"
                ])

    def finish(self):
        if self.f.closed:
            return

        self.f.flush()
        self.f.close()

        for topic, count in self.count.items():
            self.get_logger().info(f"{topic}: {count} messages")

        try:
            self.write_communication_summary()
            self.get_logger().info(f"通信统计 CSV: {self.statcsv}")
        except Exception as exc:
            self.get_logger().error(f"通信统计 CSV 生成失败: {exc}")

        if plt is None:
            return

        try:
            # 1. Existing estimated message-age chart
            fig, ax = plt.subplots(figsize=(10, 4))
            any_line = False
            for topic in (
                self.get_parameter("odom_topic").value,
                self.get_parameter("scan_topic").value,
                self.get_parameter("amcl_topic").value,
            ):
                d = self.data.get(topic)
                if d and self.finite_values(d["age"]):
                    ax.plot(d["t"], d["age"], label=topic)
                    any_line = True
            ax.set_title("Estimated Message Age (clock synchronization required)")
            ax.set_xlabel("Elapsed time (s)")
            ax.set_ylabel("Estimated age (ms)")
            ax.grid(True)
            if any_line:
                ax.legend()
            fig.tight_layout()
            fig.savefig(self.agepng, dpi=160)
            plt.close(fig)

            # 2. Linear velocity comparison
            fig, ax = plt.subplots(figsize=(12, 5))
            topics = [
                (self.get_parameter("odom_topic").value, "/odom (measured)"),
                (self.get_parameter("cmd_topic").value, "/cmd_vel (final command)"),
                (self.get_parameter("raw_cmd_topic").value, "/cmd_vel_raw (raw command)"),
            ]
            for topic, label in topics:
                d = self.data.get(topic)
                if d and self.finite_values(d["v"]):
                    ax.plot(d["t"], d["v"], label=label, linewidth=1.2)
            ax.set_title("Linear Velocity Comparison")
            ax.set_xlabel("Elapsed time (s)")
            ax.set_ylabel("Linear velocity (m/s)")
            ax.grid(True)
            ax.legend()
            fig.tight_layout()
            fig.savefig(self.velpng, dpi=160)
            plt.close(fig)

            # 3. Angular velocity comparison
            fig, ax = plt.subplots(figsize=(12, 5))
            for topic, label in topics:
                d = self.data.get(topic)
                if d and self.finite_values(d["w"]):
                    ax.plot(d["t"], d["w"], label=label, linewidth=1.2)
            ax.set_title("Angular Velocity Comparison")
            ax.set_xlabel("Elapsed time (s)")
            ax.set_ylabel("Angular velocity (rad/s)")
            ax.grid(True)
            ax.legend()
            fig.tight_layout()
            fig.savefig(self.angpng, dpi=160)
            plt.close(fig)

            # 4. Existing receive-interval chart
            fig, ax = plt.subplots(figsize=(10, 4))
            for topic, d in self.data.items():
                if topic != "/tf" and self.finite_values(d["interval"]):
                    ax.plot(d["t"], d["interval"], label=topic)
            ax.set_title("Message Receive Intervals (jitter indicator)")
            ax.set_xlabel("Elapsed time (s)")
            ax.set_ylabel("Receive interval (ms)")
            ax.grid(True)
            ax.legend()
            fig.tight_layout()
            fig.savefig(self.intpng, dpi=160)
            plt.close(fig)

            # 5. New communication diagnostic chart:
            #    top: estimated age for stamped topics;
            #    bottom: receive intervals for scan/odom/amcl.
            fig, (ax_age, ax_interval) = plt.subplots(
                2, 1, figsize=(12, 8), sharex=True
            )
            plotted_age = False
            plotted_interval = False

            monitored = [
                self.get_parameter("scan_topic").value,
                self.get_parameter("odom_topic").value,
                self.get_parameter("amcl_topic").value,
            ]
            for topic in monitored:
                d = self.data.get(topic)
                if not d:
                    continue
                ages = self.finite_values(d["age"])
                intervals = self.finite_values(d["interval"])
                if ages:
                    ax_age.plot(d["t"], d["age"], label=topic, linewidth=1.1)
                    plotted_age = True
                if intervals:
                    ax_interval.plot(
                        d["t"], d["interval"], label=topic, linewidth=1.1
                    )
                    plotted_interval = True

            ax_age.set_title(
                "Communication Diagnostics: Estimated Age and Receive Interval"
            )
            ax_age.set_ylabel("Estimated age (ms)")
            ax_age.grid(True)
            if plotted_age:
                ax_age.legend()

            ax_interval.set_xlabel("Elapsed time (s)")
            ax_interval.set_ylabel("Receive interval (ms)")
            ax_interval.grid(True)
            if plotted_interval:
                ax_interval.legend()

            fig.tight_layout()
            fig.savefig(self.commpng, dpi=160)
            plt.close(fig)

            self.get_logger().info(
                "图表已保存：\n"
                f"消息年龄图: {self.agepng}\n"
                f"速度图: {self.velpng}\n"
                f"角速度图: {self.angpng}\n"
                f"接收间隔图: {self.intpng}\n"
                f"新增通信诊断图: {self.commpng}"
            )
        except Exception as exc:
            self.get_logger().error(f"图表生成失败: {exc}")


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.finish()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
