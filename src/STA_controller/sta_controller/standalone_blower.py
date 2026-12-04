"""World-frame blower for an already-running stock Gazebo Classic world."""
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64
from gazebo_msgs.srv import ApplyLinkWrench, LinkRequest


class StandaloneBlower(Node):
    def __init__(self):
        super().__init__('sta_blower')
        self.force = self.declare_parameter('force', 2.0).value
        self.start = self.declare_parameter('start', 20.0).value
        self.duration = self.declare_parameter('duration', 5.0).value
        self.link = self.declare_parameter('link', 'burger::base_link').value
        output = Path(self.declare_parameter('output_directory', '~/.ros/sta_controller').value).expanduser()
        if not all(math.isfinite(v) for v in (self.force, self.start, self.duration)) or min(self.force, self.start)<0 or self.duration<=0:
            raise ValueError('Blower force/start must be nonnegative and duration positive')
        output.mkdir(parents=True, exist_ok=True)
        self.status_file = output/f'blower_{time.time_ns()}.json'
        self.epoch = None
        self.request = None
        self.accepted = False
        self.stop_requested = False
        self.wrench = self.create_client(ApplyLinkWrench, '/apply_link_wrench')
        self.clear = self.create_client(LinkRequest, '/clear_link_wrenches')
        self.create_subscription(Float64, '/sim/reference_epoch', self.reference_epoch,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(.02, self.tick)
        self.get_logger().info(f'Blower enabled: {self.force} N world +Y at tracking seconds {self.start}–{self.start+self.duration}')

    def reference_epoch(self, msg):
        if math.isfinite(msg.data):
            self.epoch = msg.data

    def tick(self):
        if self.epoch is None:
            return
        now = self.get_clock().now().nanoseconds*1e-9
        if now-self.epoch < self.start or self.request is not None:
            return
        if not self.wrench.service_is_ready() or not self.clear.service_is_ready():
            raise RuntimeError('Gazebo force services unavailable; use the original empty_world launch with force_system enabled')
        request = ApplyLinkWrench.Request()
        request.link_name, request.reference_frame = self.link, 'world'
        request.wrench.force.y = self.force
        # World-vertical 3 cm lever, matching the upright moderate-force case.
        request.wrench.torque.x = -.03*self.force
        request.start_time.sec, request.start_time.nanosec = divmod(round((now+.002)*1e9), 1_000_000_000)
        request.duration.sec, request.duration.nanosec = divmod(round(self.duration*1e9), 1_000_000_000)
        self.request = self.wrench.call_async(request)
        self.request.add_done_callback(self.applied)

    def applied(self, future):
        response = future.result()
        if not response or not response.success:
            raise RuntimeError(f'Blower wrench rejected: {response.status_message if response else "no response"}')
        self.accepted = True
        self.get_logger().info(f'Blower ON: {self.force} N for {self.duration} simulated seconds')

    def close(self):
        if self.clear.service_is_ready():
            request = LinkRequest.Request(); request.link_name = self.link
            rclpy.spin_until_future_complete(self, self.clear.call_async(request), timeout_sec=.5)
        self.status_file.write_text(json.dumps({
            'accepted': self.accepted, 'force_n': self.force, 'start_seconds': self.start,
            'duration_seconds': self.duration, 'reference_frame': 'world', 'link': self.link,
            'reference_epoch': self.epoch}, indent=2))


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = StandaloneBlower()
        def stop(signum, frame):
            node.stop_requested = True
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
