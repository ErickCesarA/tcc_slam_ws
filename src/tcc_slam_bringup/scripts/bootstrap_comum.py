#!/usr/bin/env python3
"""Inicializacao igual para os tres metodos; nunca usa o mapa estimado.
A leitura raw serve SOMENTE como intertravamento de seguranca pre-Nav2.
O perfil aplicado aos estimadores e registrado separadamente.
"""
import argparse
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

MOVE_S = 10.0
SETTLE_S = 1.0
SPEED = 0.08
CLEARANCE = 0.30


class Bootstrap(Node):
    def __init__(self, method):
        super().__init__("bootstrap_comum")
        self.method = method
        self.clock = None
        self.scan = None
        self.gt = None
        self.scan_wall = self.clock_wall = self.gt_wall = 0.
        self.last_cmd_time = None
        self.last_speed = None
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/raw/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, qos_profile_sensor_data)

    def on_clock(self, msg):
        t = msg.clock.sec + 1e-9*msg.clock.nanosec
        if self.clock is not None and t < self.clock:
            raise RuntimeError("clock retrocedeu durante o bootstrap")
        if self.clock is None or t > self.clock:
            self.clock_wall = time.monotonic()
        self.clock = t

    def on_scan(self, msg):
        self.scan = msg
        self.scan_wall = time.monotonic()

    def on_gt(self, msg):
        self.gt = msg
        self.gt_wall = time.monotonic()

    def ready(self):
        expected = {
            "graph": {"mrpt_graphslam_2d"},
            "rbpf": {"mrpt_rbpf_slam"},
            "ekf": {"landmark_detector", "ekf_map_builder"},
        }[self.method]
        subscribers = {i.node_name for i in self.get_subscriptions_info_by_topic("/scan")}
        if not expected <= subscribers:
            return False
        if self.method == "ekf" and not any(
            i.node_name == "mrpt_ekf_slam_2d"
            for i in self.get_subscriptions_info_by_topic("/landmark_observations")
        ):
            return False
        if os.environ.get("TCC_REQUIRE_RECORDER")=="1":
            if not any(i.node_name=="rosbag2_recorder" for i in
                       self.get_subscriptions_info_by_topic("/cmd_vel")):
                return False
        return bool(self.clock is not None and self.clock > 0 and self.fresh()
                    and self.pub.get_subscription_count() >= 1)

    def fresh(self):
        now = time.monotonic()
        return all(now - t < 3.0 for t in (self.clock_wall, self.scan_wall, self.gt_wall))

    def safe(self):
        sector = []
        for i, r in enumerate(self.scan.ranges):
            a = self.scan.angle_min + i*self.scan.angle_increment
            if abs(a) <= math.radians(20):
                if math.isinf(r) and r > 0:
                    sector.append(self.scan.range_max)
                elif math.isfinite(r) and r >= self.scan.range_min:
                    sector.append(min(r, self.scan.range_max))
        return bool(sector) and min(sector) > CLEARANCE

    def pose(self):
        p = self.gt.pose.pose.position
        return [p.x, p.y, p.z]

    def command(self, speed, force=False):
        if (not force and self.last_cmd_time is not None and self.clock is not None
                and self.last_speed == speed and self.clock-self.last_cmd_time < .1):
            return
        self.last_cmd_time = self.clock
        self.last_speed = speed
        msg = Twist()
        msg.linear.x = speed
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--method", choices=("graph", "rbpf", "ekf"), required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Bootstrap(args.method)
    report = {"policy": "common_fixed_sim_time_v1", "method": args.method,
              "duration_sim_s": MOVE_S, "settle_sim_s": SETTLE_S,
              "speed_m_s": SPEED, "clearance_m": CLEARANCE, "status": "failed"}
    try:
        deadline = time.monotonic() + 120
        while rclpy.ok() and not node.ready():
            if time.monotonic() >= deadline:
                raise RuntimeError("timeout de prontidao de sensores/assinantes")
            rclpy.spin_once(node, timeout_sec=.1)
        if not rclpy.ok():
            raise RuntimeError("ROS encerrado")
        # Espera de descoberta/repouso comum; sem consultar mapa ou estimativa.
        start = node.clock
        deadline = time.monotonic() + 180
        while rclpy.ok() and node.clock-start < 2.0:
            if time.monotonic() >= deadline or not node.fresh():
                raise RuntimeError("clock/sensores pararam no repouso inicial")
            node.command(0.)
            rclpy.spin_once(node, timeout_sec=.05)
        start = node.clock
        report.update(start_sim_s=start, start_gt_xyz=node.pose(),status="running")
        target=os.environ.get("TCC_BOOTSTRAP_REPORT")
        if target:
            path=Path(target);tmp=path.with_suffix(".tmp")
            tmp.write_text(json.dumps(report,indent=2)+"\n")
            tmp.replace(path)
        while rclpy.ok() and node.clock-start < MOVE_S+SETTLE_S:
            if time.monotonic() >= deadline or not node.fresh():
                raise RuntimeError("clock/sensores pararam durante bootstrap")
            moving = node.clock-start < MOVE_S
            if moving and not node.safe():
                raise RuntimeError("intertravamento LiDAR raw: caminho frontal insuficiente")
            node.command(SPEED if moving else 0.)
            rclpy.spin_once(node, timeout_sec=.05)
        if not rclpy.ok():
            raise RuntimeError("ROS encerrado")
        end = node.pose()
        distance = math.hypot(end[0]-report["start_gt_xyz"][0], end[1]-report["start_gt_xyz"][1])
        report.update(end_sim_s=node.clock, end_gt_xyz=end, gt_displacement_m=distance)
        if not .60 <= distance <= 1.0:
            raise RuntimeError(f"Deslocamento comum fora da faixa piloto: {distance:.3f} m")
        report["status"] = "ok"
    except (RuntimeError, KeyboardInterrupt) as exc:
        report["status"]="failed"
        report["reason"] = str(exc)
    finally:
        if rclpy.ok():
            for _ in range(5):
                node.command(0., force=True)
                time.sleep(.05)
        report["final_clock_s"] = node.clock
        print("TCC_BOOTSTRAP " + json.dumps(report, allow_nan=False), flush=True)
        target = os.environ.get("TCC_BOOTSTRAP_REPORT")
        if target:
            path = Path(target)
            tmp = path.with_suffix(".tmp")
            tmp.write_text(json.dumps(report, indent=2) + "\n")
            tmp.replace(path)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if report["status"] == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
