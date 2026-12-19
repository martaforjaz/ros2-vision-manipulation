"""ROS 2 Jazzy launch/transport/restart integration test for an isolated domain."""

import json
import os
import signal
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def test_station():
    rclpy.init()
    client = rclpy.create_node("commission_smoke")
    responses = []
    images = []
    sender = client.create_publisher(String, "workcell/request", 10)
    received = client.create_subscription(
        String, "workcell/result", lambda msg: responses.append(json.loads(msg.data)), 10
    )
    observation = client.create_subscription(
        Image,
        "workcell/observation",
        lambda m: images.append((m.encoding, m.width, m.height, len(m.data))),
        qos_profile_sensor_data,
    )

    def until(predicate, timeout=15.0):
        deadline = monotonic() + timeout
        while not predicate():
            if monotonic() >= deadline:
                raise TimeoutError(
                    f"ROS 2 response timeout, {len(images)} images and {len(responses)} results"
                )
            rclpy.spin_once(client, timeout_sec=0.1)

    def send(key, case):
        size = len(responses)
        sender.publish(String(data=json.dumps(dict(id=key, case=case, seed=702))))
        until(lambda: len(responses) > size)
        answer = responses[-1]
        print(key, answer["status"], "motions", answer["motion_count"], flush=True)
        assert answer["id"] == key
        return answer

    with TemporaryDirectory() as temp:
        path = Path(temp) / "test.sqlite"
        for i in range(2):
            process = subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "vision_grasp",
                    "commission",
                    "--ros-args",
                    "-p",
                    "journal:=" + str(path),
                ],
                start_new_session=True,
            )
            try:
                until(
                    lambda: (
                        sender.get_subscription_count() > 0
                        and received.get_publisher_count() > 0
                        and observation.get_publisher_count() > 0
                    )
                )
                if i == 0:
                    first = send("A", "occluded_pick")
                    assert (
                        first["accepted"] and first["attempts"] == 3 and first["motion_count"] == 1
                    )
                    until(lambda: len(images) > 0)
                    assert set(images) == {("mono8", 800, 760, 608000)}
                    assert send("B", "stale_stream")["motion_count"] == 0
                    assert send("C", "grip_loss")["status"] == "grip_lost"
                    assert send("D", "release_offset")["status"] == "placement_mismatch"
                    assert send("E", "unreachable")["status"] == "unreachable"
                    assert send("A", "nominal")["status"] == "id_conflict"
                else:
                    replay = send("A", "occluded_pick")
                    assert replay["accepted"] and replay["replayed"] and replay["motion_count"] == 0
                    assert send("F", "nominal")["accepted"]
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=8)
            until(lambda: sender.get_subscription_count() == 0)
    client.destroy_node()
    rclpy.shutdown()
    print("PASS: ROS transport, fault refusals, restart and replay", flush=True)


if __name__ == "__main__":
    test_station()
