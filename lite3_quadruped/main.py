#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""lite3_quadruped — Lite3 quadruped chassis primitive.

Owns ``robonix/primitive/chassis/*``.

Lifecycle:
    on_init     — spawn transfer ROS2 nodes (jetson2motion, jetson2app,
                  sensor_checker) → create cmd_vel publisher → wait for
                  /leg_odom2 → declare twist_in/odom contracts.
    on_shutdown — kill transfer subprocess.

Config (from manifest's ``config:`` block, delivered via Driver(CMD_INIT)):
    odom_topic       default "/leg_odom2"        (env LITE3_ODOM_TOPIC)
    twist_in_topic   default "/cmd_vel"           (env LITE3_CMD_VEL_TOPIC)
    target_ip        default "192.168.1.120"      motion host UDP address
    target_port      default 43893
    local_port       default 43897
    app_port         default 43899
"""
from __future__ import annotations

import json
import logging
import math
import os
import signal
import subprocess
import time
from pathlib import Path

from robonix_api import Primitive, Ok, Err, Deferred

logging.basicConfig(
    level=os.environ.get("LITE3_LOG_LEVEL", "INFO"),
    format="[lite3] %(message)s",
)
log = logging.getLogger("lite3")

lite3_quadruped = Primitive(id="lite3_quadruped", namespace="robonix/primitive/chassis")

cmd_vel_pub = None

_pkg_root: Path = Path(__file__).resolve().parent.parent
_transfer_proc: subprocess.Popen | None = None

import chassis_pb2  # noqa: E402
import std_msgs_pb2  # noqa: E402


# ── transfer ROS2 subprocess management ───────────────────────────────────
def _spawn_transfer(cfg: dict) -> None:
    """Spawn transfer ROS2 nodes (jetson2motion, jetson2app, sensor_checker).

    The transfer package bridges UDP ↔ ROS2 for Lite3 motion host
    communication. See ``src/Lite3_ROS/src/transfer/launch/``.
    """
    global _transfer_proc
    env = dict(os.environ)
    # Pass cfg as env vars for the subprocess (launch file reads ROS params;
    # env vars are available for future extensibility).
    env["TRANSFER_TARGET_IP"] = str(cfg.get("target_ip", "192.168.1.120"))
    env["TRANSFER_TARGET_PORT"] = str(cfg.get("target_port", "43893"))
    env["TRANSFER_LOCAL_PORT"] = str(cfg.get("local_port", "43897"))
    env["TRANSFER_APP_PORT"] = str(cfg.get("app_port", "43899"))

    log_path = _pkg_root / "rbnx-build" / "data" / "transfer.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh = open(log_path, "ab", buffering=0)
    log.info("spawning transfer: target_ip=%s target_port=%s → %s",
             env["TRANSFER_TARGET_IP"], env["TRANSFER_TARGET_PORT"], log_path)
    _transfer_proc = subprocess.Popen(
        ["ros2", "launch", "transfer", "transfer_launch.py"],
        env=env,
        stdout=log_fh, stderr=log_fh,
        start_new_session=True,
    )


def _kill_transfer() -> None:
    """Kill the transfer subprocess group (SIGTERM → SIGKILL fallback)."""
    p = _transfer_proc
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(p.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        p.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass


@lite3_quadruped.grpc(
    "robonix/primitive/chassis/move",
    description="Drive Lite3 quadruped using ROS2 Twist commands.",
)
def move(req: "chassis_pb2.ExecuteMoveCommand_Request") -> "chassis_pb2.ExecuteMoveCommand_Response":
    global cmd_vel_pub
    if cmd_vel_pub is None:
        return chassis_pb2.ExecuteMoveCommand_Response(
            status=std_msgs_pb2.String(data=json.dumps({"error": "ROS2 not initialized"})),
        )

    msg = req.command
    speed_mps = float(os.environ.get("LITE3_QUADRUPED_SPEED_MPS", "0.2"))
    ang_speed_rps = float(os.environ.get("LITE3_QUADRUPED_ANG_SPEED_RPS", "0.6"))
    default_dur = float(os.environ.get("LITE3_QUADRUPED_CMD_DURATION_SEC", "1.0"))

    from geometry_msgs.msg import Twist  # type: ignore

    tw = Twist()
    if float(getattr(msg, "forward_m", 0.0)) != 0.0:
        forward_m = float(msg.forward_m)
        sign = 1.0 if forward_m > 0 else -1.0
        tw.linear.x = sign * speed_mps
        duration = abs(forward_m) / speed_mps
        mode = "forward_m"
    elif float(getattr(msg, "rotate_deg", 0.0)) != 0.0:
        rotate_deg = float(msg.rotate_deg)
        rad = math.radians(rotate_deg)
        sign = 1.0 if rad > 0 else -1.0
        tw.angular.z = sign * ang_speed_rps
        duration = abs(rad) / ang_speed_rps
        mode = "rotate_deg"
    else:
        tw.linear.x = float(getattr(msg, "linear_x", 0.0))
        tw.linear.y = float(getattr(msg, "linear_y", 0.0))
        tw.linear.z = float(getattr(msg, "linear_z", 0.0))
        tw.angular.x = float(getattr(msg, "angular_x", 0.0))
        tw.angular.y = float(getattr(msg, "angular_y", 0.0))
        tw.angular.z = float(getattr(msg, "angular_z", 0.0))
        duration = float(getattr(msg, "duration_sec", 0.0))
        if duration <= 0.0:
            duration = default_dur
        mode = "velocity"

    stop = Twist()
    steps = max(1, int(duration / 0.1))
    for _ in range(steps):
        cmd_vel_pub.publish(tw)
        time.sleep(0.1)
    cmd_vel_pub.publish(stop)

    return chassis_pb2.ExecuteMoveCommand_Response(
        status=std_msgs_pb2.String(data=json.dumps({
            "status": "done",
            "mode": mode,
            "duration_sec": duration,
            "linear_x": tw.linear.x,
            "angular_z": tw.angular.z,
        })),
    )


@lite3_quadruped.on_init
def init(cfg):
    """INACTIVE: spawn transfer ROS2 nodes, create publisher, wait for odom."""
    global cmd_vel_pub

    odom_topic = cfg.get("odom_topic") or os.environ.get("LITE3_ODOM_TOPIC", "/leg_odom2")
    twist_in_topic = cfg.get("twist_in_topic") or os.environ.get("LITE3_CMD_VEL_TOPIC", "/cmd_vel")

    # 1. Spawn transfer ROS2 nodes (jetson2motion, jetson2app, sensor_checker)
    #    These bridge UDP ↔ ROS2, producing /leg_odom2, /imu/data, /joint_states
    #    and consuming /cmd_vel.
    try:
        _spawn_transfer(cfg)
    except Exception as e:
        _kill_transfer()
        return Err(f"spawn transfer failed: {e}")

    from geometry_msgs.msg import Twist  # type: ignore

    cmd_vel_pub = lite3_quadruped.create_publisher(
        "robonix/primitive/chassis/twist_in",
        topic=twist_in_topic,
        msg_type=Twist,
        qos="reliable",
        declare=False,
    )
    lite3_quadruped.declare_ros2_topic(
        "robonix/primitive/chassis/twist_in",
        twist_in_topic,
        qos="reliable",
    )
    lite3_quadruped.declare_ros2_topic(
        "robonix/primitive/chassis/odom",
        odom_topic,
        qos="reliable",
    )

    # 2. Wait for the odometry topic that transfer should produce
    if not lite3_quadruped.wait_for_topic(odom_topic, "nav_msgs/msg/Odometry", 15.0):
        _kill_transfer()
        return Deferred(f"ROS2 odom topic {odom_topic} not available")
    return Ok()


@lite3_quadruped.on_shutdown
def shutdown():
    """Clean up transfer subprocess on primitive shutdown."""
    _kill_transfer()
    return Ok()


if __name__ == "__main__":
    lite3_quadruped.run()
