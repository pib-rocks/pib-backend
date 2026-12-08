"""ROS 2 entry point on pib: frames from the camera node's services, the guide page on port 8095.

    ros2 run object_scan object_scan --ros-args -p config:=/app/config/object_scan.yaml -p out_dir:=/data/objects

Uses only services the camera node already offers (get_camera_image, get_depth_frame, get_scene); it never opens
the OAK itself, so it can run beside the camera node. Nothing here moves the robot."""

from __future__ import annotations

from pathlib import Path


def main(args=None) -> None:
    import rclpy
    from rclpy.node import Node

    from . import config
    from .run import run
    from .sources import RosCameraSource

    rclpy.init(args=args)
    node = Node("object_scan")
    node.declare_parameter("config", "")
    node.declare_parameter("out_dir", "/data/skill-lab/objects")
    node.declare_parameter("host", "0.0.0.0")
    node.declare_parameter("port", 8095)
    node.declare_parameter("name", "object")
    p = lambda k: node.get_parameter(k).value
    cfg = config.load(p("config") or None, {"web": {"host": p("host"), "port": int(p("port"))}})
    src = RosCameraSource(node, cfg.get("camera", {}))
    try:
        guide = run(src, cfg, Path(p("out_dir")), name=p("name"), linger_s=float("inf"))
        for w in src.warnings:
            node.get_logger().warning(w)
        if guide.out_dir:
            node.get_logger().info(f"scan saved in {guide.out_dir}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
