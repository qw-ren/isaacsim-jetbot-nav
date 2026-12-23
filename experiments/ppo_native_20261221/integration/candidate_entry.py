#!/usr/bin/env python3
"""Integration entry: preserve delivered policy bytes, close an invalid ROS context cleanly."""
from pathlib import Path
import sys
here = Path(__file__).resolve().parent
# Cloud copies keep deployment/ beside this wrapper; the repository retains
# the unmodified delivery in ../received/. Neither rewrites frozen runtime files.
policy_roots = [here / 'deployment' / 'rl', here.parent / 'received' / 'rl']
policy_root = next((p for p in policy_roots if (p / 'deploy_native_candidate.py').is_file()), None)
if policy_root is None:
    raise FileNotFoundError('Original V67 delivery is required beside the integration wrapper')
sys.path.insert(0, str(policy_root))
import rclpy
from rclpy.executors import ExternalShutdownException
from deploy_native_candidate import JetBotPpoPolicy

def main():
    rclpy.init()
    node = None
    try:
        node = JetBotPpoPolicy()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            # SIGINT may already invalidate DDS. The existing owned gate/mux
            # shutdown and source-timeout paths remain responsible for physical zero.
            if node.context.ok():
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
