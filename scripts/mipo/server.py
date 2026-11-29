import asyncio
import json
import logging
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import websockets
from websockets.exceptions import ConnectionClosed
import yaml

from model import move_group_parameters, robot_model
from planning import Planner, PlanningError

APP = Path(__file__).resolve().parent
LOG = logging.getLogger("mipo")


class WebSocketPlanner:
    def __init__(self, planner):
        self.planner = planner
        self.busy = asyncio.Lock()

    @staticmethod
    async def send(socket, request_id, status, **body):
        await socket.send(json.dumps({"request_id": request_id, "status": status, **body}, allow_nan=False))

    async def solve(self, socket, request, stop):
        request_id = request["request_id"]
        deadline = time.monotonic() + request.get("timeout_ms", 12000) / 1000

        def check():
            if stop.is_set():
                raise PlanningError("cancelled", "planning request cancelled")
            if time.monotonic() >= deadline:
                raise PlanningError("deadline_exceeded", "planning deadline exceeded")

        try:
            async with self.busy:
                result = await asyncio.to_thread(self.planner.plan, request, check)
                check()
                await self.send(socket, request_id, "ok", **result)
        except ConnectionClosed:
            pass
        except PlanningError as error:
            if not socket.closed:
                await self.send(socket, request_id, "error", code=error.code, message=str(error))
        except Exception:
            LOG.exception("planning failed for %s", request_id)
            if not socket.closed:
                await self.send(socket, request_id, "error", code="internal_error",
                                message="planner failed; see container logs")

    async def handle(self, socket):
        active = None
        active_id = None
        stop = None
        try:
            async for raw in socket:
                request_id = None
                try:
                    request = json.loads(raw)
                    if not isinstance(request, dict):
                        raise ValueError
                    request_id = request.get("request_id")
                    if not isinstance(request_id, str) or not 1 <= len(request_id) <= 64:
                        raise ValueError
                except (ValueError, UnicodeError):
                    await self.send(socket, None, "error", code="invalid_request",
                                    message="expected a JSON object and a request_id of 1–64 characters")
                    continue

                operation = request.get("type")
                if operation == "status":
                    await self.send(socket, request_id, "ok", scene_id=self.planner.scene["name"],
                                    virtual_only=self.planner.scene.get("virtual_only", True), busy=self.busy.locked())
                elif operation == "cancel":
                    if active is not None and not active.done() and request_id == active_id:
                        stop.set()
                        await self.send(socket, request_id, "cancel_requested")
                    else:
                        await self.send(socket, request_id, "error", code="unknown_request")
                elif operation == "plan":
                    timeout = request.get("timeout_ms", 12000)
                    if type(timeout) is not int or not 500 <= timeout <= 30000:
                        await self.send(socket, request_id, "error", code="invalid_timeout")
                    elif self.busy.locked() or (active is not None and not active.done()):
                        await self.send(socket, request_id, "error", code="busy")
                    else:
                        active_id = request_id
                        stop = threading.Event()
                        active = asyncio.create_task(self.solve(socket, request, stop))
                        # Let the worker reserve the shared MoveIt clients before accepting another request.
                        await asyncio.sleep(0)
                else:
                    await self.send(socket, request_id, "error", code="invalid_operation")
        finally:
            if active is not None:
                stop.set()
                try:
                    await active
                except ConnectionClosed:
                    pass


async def run(planner):
    shutdown = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(sig, shutdown.set)
    endpoint = WebSocketPlanner(planner)
    port = int(os.getenv("MIPO_PORT", "8795"))
    async with websockets.serve(endpoint.handle, "127.0.0.1", port, max_size=65536):
        LOG.info("planner for %s ready at ws://127.0.0.1:%d", planner.scene["name"], port)
        await shutdown.wait()


def main():
    logging.basicConfig(level=logging.INFO)
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID") not in {"107", "108"}:
        raise RuntimeError("planner requires isolated ROS domain 107 or 108")
    urdf, srdf, bounds = robot_model(APP / "model")
    scene_path = Path(os.getenv("MIPO_SCENE_FILE", str(APP / "virtual_scene.yaml")))
    scene = yaml.safe_load(scene_path.read_text())
    if type(scene.get("virtual_only", True)) is not bool:
        raise ValueError("scene virtual_only must be a boolean")
    with tempfile.TemporaryDirectory(prefix="mipo-") as directory:
        params = Path(directory) / "move_group.yaml"
        params.write_text(yaml.safe_dump(move_group_parameters(urdf, srdf)))
        move_group = subprocess.Popen([
            "/opt/ros/humble/lib/moveit_ros_move_group/move_group", "--ros-args", "--params-file", str(params),
        ])
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("mipo_planning_client")
        try:
            planner = Planner(node, scene, bounds)
            planner.initialize()
            asyncio.run(run(planner))
        finally:
            node.destroy_node()
            rclpy.shutdown()
            move_group.terminate()
            try:
                move_group.wait(timeout=5)
            except subprocess.TimeoutExpired:
                move_group.kill()
                move_group.wait()


if __name__ == "__main__":
    main()
