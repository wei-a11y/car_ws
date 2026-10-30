#!/usr/bin/env python3
import csv, math, os
from datetime import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration
try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

class Recorder(Node):
    def __init__(self):
        super().__init__("path_tracking_recorder")
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("output_dir", "~/cars_ws/car_ws/logs")
        self.declare_parameter("target_frame", "odom")
        self.outdir = os.path.expanduser(self.get_parameter("output_dir").value)
        self.target = self.get_parameter("target_frame").value
        os.makedirs(self.outdir, exist_ok=True)
        tag = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csvpath = os.path.join(self.outdir, f"path_tracking_{tag}.csv")
        self.trajpng = os.path.join(self.outdir, f"path_tracking_{tag}_trajectory.png")
        self.errpng = os.path.join(self.outdir, f"path_tracking_{tag}_error.png")
        self.start_ns = self.get_clock().now().nanoseconds
        self.path = []
        self.rows = []
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)
        self.f = open(self.csvpath, "w", newline="", buffering=1)
        self.w = csv.writer(self.f)
        self.w.writerow(["elapsed_s","stamp_s","frame","x_m","y_m","yaw_rad","nearest_path_error_m","linear_x_mps","angular_z_radps"])
        self.create_subscription(Path, self.get_parameter("plan_topic").value, self.on_path, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f"CSV: {self.csvpath}; target frame: {self.target}")
        if plt is None: self.get_logger().warning("缺少 matplotlib：CSV可用但不会生成图表")

    def stamp(self, h): return h.stamp.sec + h.stamp.nanosec/1e9

    def on_path(self, msg):
        result=[]
        for p in msg.poses:
            ps=PoseStamped(); ps.header=p.header
            if not ps.header.frame_id: ps.header.frame_id=msg.header.frame_id
            ps.pose=p.pose
            try:
                q=self.tfbuf.transform(ps,self.target,timeout=Duration(seconds=0.15))
                result.append((q.pose.position.x,q.pose.position.y))
            except Exception as e:
                self.get_logger().warning(f"无法将 /plan 转到 {self.target}: {e}", throttle_duration_sec=5.0)
                return
        if result:
            self.path=result
            self.get_logger().info(f"规划路径更新：{len(result)} 点，frame={self.target}")

    def on_odom(self,msg):
        x,y=msg.pose.pose.position.x,msg.pose.pose.position.y
        frame=msg.header.frame_id or self.target
        if frame != self.target:
            ps=PoseStamped(); ps.header=msg.header; ps.pose=msg.pose.pose
            try:
                q=self.tfbuf.transform(ps,self.target,timeout=Duration(seconds=0.15))
                x,y=q.pose.position.x,q.pose.position.y
            except Exception as e:
                self.get_logger().warning(f"无法将 /odom 从 {frame} 转到 {self.target}: {e}", throttle_duration_sec=5.0)
                return
        elapsed=(self.get_clock().now().nanoseconds-self.start_ns)/1e9
        err=min((math.hypot(x-px,y-py) for px,py in self.path), default=float("nan"))
        tw=msg.twist.twist
        self.rows.append((elapsed,x,y,err,tw.linear.x,tw.angular.z))
        self.w.writerow([f"{elapsed:.6f}",f"{self.stamp(msg.header):.9f}",self.target,
                         f"{x:.6f}",f"{y:.6f}",f"{yaw(msg.pose.pose.orientation):.6f}",
                         f"{err:.6f}" if math.isfinite(err) else "",
                         f"{tw.linear.x:.6f}",f"{tw.angular.z:.6f}"])

    def finish(self):
        self.f.flush(); self.f.close()
        if not self.rows:
            self.get_logger().warning("没有收到有效 /odom；检查话题和QoS")
            return
        e=[r[3] for r in self.rows if math.isfinite(r[3])]
        if e:
            self.get_logger().info(f"路径偏差 mean={sum(e)/len(e):.3f} m, RMSE={math.sqrt(sum(v*v for v in e)/len(e)):.3f} m, max={max(e):.3f} m")
        if plt is None: return
        fig,ax=plt.subplots(figsize=(9,7))
        if self.path: ax.plot([p[0] for p in self.path],[p[1] for p in self.path],label="Planned /plan")
        ax.plot([r[1] for r in self.rows],[r[2] for r in self.rows],label="Actual /odom")
        ax.set_title("Planned path vs actual trajectory"); ax.set_xlabel(f"X ({self.target}, m)"); ax.set_ylabel(f"Y ({self.target}, m)")
        ax.axis("equal"); ax.grid(True); ax.legend(); fig.tight_layout(); fig.savefig(self.trajpng,dpi=160); plt.close(fig)
        valid=[r for r in self.rows if math.isfinite(r[3])]
        if valid:
            fig,ax=plt.subplots(figsize=(10,4))
            ax.plot([r[0] for r in valid],[r[3] for r in valid])
            ax.set_title("Distance to nearest sampled planned-path point"); ax.set_xlabel("Elapsed time (s)"); ax.set_ylabel("Error (m)"); ax.grid(True); fig.tight_layout(); fig.savefig(self.errpng,dpi=160); plt.close(fig)
        self.get_logger().info(f"轨迹图: {self.trajpng}; 误差图: {self.errpng}")

def main():
    rclpy.init(); node=Recorder()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        try: node.finish()
        finally:
            node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
if __name__=="__main__": main()