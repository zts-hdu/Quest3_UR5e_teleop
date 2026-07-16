"""Command-line gripper diagnostics for the Quest3 UR5e teleop package."""

from __future__ import annotations

import argparse
import time

from .gripper import GripperConfig, SerialGripper


class PrintLogger:
    """Logger shim for running the gripper driver outside ROS."""

    def info(self, message: str) -> None:
        print(f"[INFO] {message}")

    def warning(self, message: str) -> None:
        print(f"[WARN] {message}")

    def error(self, message: str) -> None:
        print(f"[ERROR] {message}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Directly test a Robotiq 2F gripper on a serial port."
    )
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--slave-id", type=int, default=9)
    parser.add_argument("--speed", type=int, default=128)
    parser.add_argument("--force", type=int, default=80)
    parser.add_argument(
        "--action",
        choices=("activate", "open", "close", "cycle", "position"),
        default="cycle",
    )
    parser.add_argument("--position", type=int, default=128)
    parser.add_argument("--delay", type=float, default=1.0)
    args = parser.parse_args()

    config = GripperConfig(
        enabled=True,
        protocol="robotiq_2f",
        port=args.port,
        baudrate=args.baudrate,
        slave_id=args.slave_id,
        speed=args.speed,
        force=args.force,
        activate_on_start=True,
        strict=True,
    )
    gripper = SerialGripper(config, PrintLogger())
    gripper.start()
    try:
        if args.action == "activate":
            return
        if args.action == "position":
            gripper.set_position(args.position, force=True)
            time.sleep(args.delay)
            return
        if args.action in ("close", "cycle"):
            gripper.set_closed(True, force=True)
            time.sleep(args.delay)
        if args.action in ("open", "cycle"):
            gripper.set_closed(False, force=True)
            time.sleep(args.delay)
    finally:
        gripper.stop()


if __name__ == "__main__":
    main()
