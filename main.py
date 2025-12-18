import os
import argparse
import threading
import uvicorn
import rclpy

from commander_core import CommanderCore
from http_api import create_app


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--waypoints", type=str, default=None, help="Path to waypoints JSON")
    parser.add_argument("--host", type=str, default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()

    rclpy.init()
    core = CommanderCore()

    app = create_app(core)

    def run_uvicorn():
        uvicorn.run(app, host=args.host, port=args.port)

    api_thread = threading.Thread(target=run_uvicorn, daemon=True)
    api_thread.start()
    core.get_logger().info(f"HTTP API running on http://{args.host}:{args.port} (Swagger: /docs)")

    try:
        rclpy.spin(core)
    except KeyboardInterrupt:
        core.get_logger().info("KeyboardInterrupt, shutting down")
    finally:
        core.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
