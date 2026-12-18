#!/usr/bin/env python3

import argparse
import json
import os
from pathlib import Path
import math
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from rclpy.time import Time

from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid

from tf2_ros import Buffer, TransformListener


class ReadinessMonitor(Node):

    def __init__(self, mode, node_name=None):

        super().__init__(node_name or ("readiness_monitor_" + mode))

        self.mode = mode

        self.clock_time = None
        self.clock_count = 0

        self.scan_received = False
        self.odom_received = False
        self.map_received = False
        self.scan_wall = self.odom_wall = self.gt_wall = None

        self.clock_reset = False
        self.ready = False
        self.missing = ["initializing"]

        self.last_clock_jump_wall = time.monotonic()
        self.clock_stable_seconds = 5.0
        self.last_clock_progress_wall = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
        )

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        clock_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(
            Clock,
            "/clock",
            self.clock_callback,
            clock_qos,
        )

        self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            sensor_qos,
        )

        self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            sensor_qos,
        )

        self.create_subscription(Odometry, "/ground_truth/odom", self.gt_callback, sensor_qos)

        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            map_qos,
        )

        self.timer = self.create_timer(
            1.0,
            self.check_readiness,
        )

        self.get_logger().info(
            f"Monitor iniciado: {mode}"
        )

    def clock_callback(self, msg):

        current_time = (
            msg.clock.sec
            + msg.clock.nanosec * 1e-9
        )

        if not math.isfinite(current_time):
            return

        now = time.monotonic()

        if (
            self.clock_time is not None
            and current_time < self.clock_time
        ):

            self.get_logger().warning(
                "Retrocesso no relógio detectado."
            )

            self.last_clock_jump_wall = now

            self.clock_count = 0

            self.scan_received = False
            self.odom_received = False
            self.map_received = False

            self.tf_buffer.clear()

        elif (
            self.clock_time is None
            or current_time > self.clock_time
        ):

            self.last_clock_progress_wall = now

        self.clock_time = current_time
        self.clock_count += 1

    def scan_callback(self, msg):

        if len(msg.ranges) > 0:
            self.scan_received = True
            self.scan_wall = time.monotonic()

    def odom_callback(self, msg):

        if (
            msg.header.frame_id == "odom"
            and msg.child_frame_id == "base_link"
        ):
            self.odom_received = True
            self.odom_wall = time.monotonic()

    def gt_callback(self, msg):
        if msg.header.frame_id == "world" and (msg.header.stamp.sec or msg.header.stamp.nanosec):
            self.gt_wall = time.monotonic()

    def map_callback(self, msg):

        if (
            msg.info.width > 0
            and msg.info.height > 0
            and msg.header.frame_id == "map"
            and len(msg.data) == msg.info.width * msg.info.height
            and any(v >= 0 for v in msg.data)
        ):
            self.map_received = True

    def check_tf(self, target, source):

        try:

            return self.tf_buffer.can_transform(
                target,
                source,
                Time(),
            )

        except Exception:
            return False

    def check_readiness(self):

        now = time.monotonic()

        clock_stable = (
            now - self.last_clock_jump_wall
            >= self.clock_stable_seconds
        )

        clock_progressing = (
            self.last_clock_progress_wall is not None
            and now - self.last_clock_progress_wall < 2.0
        )

        clock_ok = (
            self.clock_count >= 5
            and clock_stable
            and clock_progressing
        )

        scan_ok = bool(self.scan_received and self.scan_wall is not None and now-self.scan_wall < 3.0)
        odom_ok = bool(self.odom_received and self.odom_wall is not None and now-self.odom_wall < 3.0)
        gt_ok = self.gt_wall is not None and now-self.gt_wall < 3.0
        pubs_ok = all(self.count_publishers(t) == 1 for t in ("/scan", "/odom", "/imu/data", "/ground_truth/odom"))

        tf_odom_lidar = self.check_tf(
            "odom",
            "lidar_link",
        )

        if self.mode == "pre_slam":

            conditions = {
                "clock": clock_ok,
                "ground_truth": gt_ok,
                "publicadores_sensores": pubs_ok,
                "scan": scan_ok,
                "odom": odom_ok,
                "tf_odom_lidar": tf_odom_lidar,
            }

        elif self.mode == "pre_nav":

            tf_map_base = self.check_tf(
                "map",
                "base_link",
            )

            conditions = {
                "clock": clock_ok,
                "ground_truth": gt_ok,
                "publicadores_sensores": pubs_ok,
                "scan": scan_ok,
                "odom": odom_ok,
                "map": self.map_received and self.count_publishers("/map") == 1,
                "tf_odom_lidar": tf_odom_lidar,
                "tf_map_base": tf_map_base,
            }

        else:
            self.get_logger().error(
                "Modo desconhecido."
            )
            return

        if os.environ.get("TCC_REQUIRE_RECORDER")=="1":
            must=("/clock","/raw/scan","/raw/odom","/raw/imu/data","/raw/tf",
                  "/scan","/odom","/imu/data","/tf","/tf_static","/ground_truth/odom",
                  "/sensor_uncertainty/status")
            conditions["recorder"] = all(any(x.node_name=="rosbag2_recorder" for x in
                self.get_subscriptions_info_by_topic(t)) for t in must)
        missing = [
            name
            for name, value in conditions.items()
            if not value
        ]

        self.missing = missing
        if missing:

            self.get_logger().info(
                "Aguardando: " + ", ".join(missing)
            )

            return

        self.ready = True

        self.get_logger().info(
            "Todas as condições foram atendidas."
        )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        choices=["pre_slam", "pre_nav"],
        required=True,
    )

    parser.add_argument("--node-name", default=None)
    parser.add_argument("--timeout", type=float, default=0.0,
                        help="Tempo maximo de espera em segundos reais; zero desativa.")

    args = parser.parse_args()

    rclpy.init()

    node = ReadinessMonitor(args.mode, args.node_name)
    inicio_espera = time.monotonic()

    try:

        while rclpy.ok() and not node.ready:

            rclpy.spin_once(
                node,
                timeout_sec=0.2,
            )
            if args.timeout > 0 and time.monotonic() - inicio_espera >= args.timeout:
                node.get_logger().error(
                    f"TIMEOUT: prontidao {args.mode} nao atingida apos {args.timeout:.0f}s reais."
                )
                break

        success = node.ready

    except KeyboardInterrupt:

        success = False

    finally:
        folder=os.environ.get("TCC_PHASE_REPORT_DIR")
        if folder:
            target=Path(folder)/(node.get_name()+".json")
            temp=target.with_suffix(".tmp")
            temp.write_text(json.dumps({"mode":node.mode,"status":"ok" if node.ready else "failed",
                "missing":node.missing,"clock_s":node.clock_time},indent=2)+"\n",encoding="utf-8")
            temp.replace(target)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == "__main__":

    raise SystemExit(main())
