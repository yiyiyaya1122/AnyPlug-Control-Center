#!/usr/bin/env python3
"""Wait for the Device Manager that owns this tmux session."""
import sys
from time import monotonic, sleep

import rclpy

from anyplug_interfaces.srv import ManageDevice


def run(action, token, timeout):
    rclpy.init()
    node = rclpy.create_node("anyplug_session_control")
    client = node.create_client(ManageDevice, "/anyplug/device_manager/manage")
    deadline = monotonic() + timeout
    request = ManageDevice.Request(operation="shutdown" if action == "stop" else "session_status", model=token)
    try:
        while monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=min(0.25, max(0., deadline - monotonic()))):
                continue
            pending = client.call_async(request)
            rclpy.spin_until_future_complete(node, pending, timeout_sec=max(0., deadline - monotonic()))
            if not pending.done():
                break
            reply = pending.result()
            if not reply.accepted:
                print(reply.message, file=sys.stderr)
                return 1
            if action != "stop" or reply.message == "stopped":
                print(reply.message)
                return 0
            sleep(.25)
        print(f"Timed out waiting for Device Manager ({action})", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(run(sys.argv[1], sys.argv[2], float(sys.argv[3])))
