"""Request a drawing, check the camera result and track the outcome of each round."""
import collections
import math
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt32

from pattern_interfaces.msg import DrawStatus, PatternDetection, PatternRequest

WAIT_READY, IDLE, WAIT_DRAW, WAIT_DETECT, WAIT_PARK, FINISHED = (
    'WAIT_READY', 'IDLE', 'WAIT_DRAW', 'WAIT_DETECT', 'WAIT_PARK', 'FINISHED')

Result = collections.namedtuple('Result', 'round requested detected confidence x y error_mm outcome')


class Coordinator(Node):
    def __init__(self):
        super().__init__('coordinator')
        self.declare_parameter('patterns', ['CIRCLE', 'SQUARE', 'TRIANGLE', 'STAR', 'ZIGZAG'])
        self.declare_parameter('rounds', 20)
        self.declare_parameter('size_min', 0.08)
        self.declare_parameter('size_max', 0.16)
        self.declare_parameter('center_jitter', 0.04)         # +/- metres around the table centre
        self.declare_parameter('rotation_min_deg', 0.0)
        self.declare_parameter('rotation_max_deg', 360.0)
        self.declare_parameter('seed', 42)
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('draw_timeout', 240.0)
        self.declare_parameter('detect_timeout', 60.0)
        self.declare_parameter('park_timeout', 30.0)
        self.declare_parameter('pause_between_rounds', 1.0)
        self.declare_parameter('position_tolerance', 0.03)    # centre error accepted as "good" [m]

        gp = self.get_parameter
        self.patterns = [str(p).upper() for p in gp('patterns').value]
        self.total_rounds = int(gp('rounds').value)
        self.size_range = (float(gp('size_min').value), float(gp('size_max').value))
        self.jitter = float(gp('center_jitter').value)
        self.rot_range = (float(gp('rotation_min_deg').value), float(gp('rotation_max_deg').value))
        self.start_delay = float(gp('start_delay').value)
        self.draw_timeout = float(gp('draw_timeout').value)
        self.detect_timeout = float(gp('detect_timeout').value)
        self.park_timeout = float(gp('park_timeout').value)
        self.pause = float(gp('pause_between_rounds').value)
        self.pos_tol = float(gp('position_tolerance').value)
        self.rng = random.Random(int(gp('seed').value))

        self.req_pub = self.create_publisher(PatternRequest, '/pattern_request', 10)
        self.obs_pub = self.create_publisher(UInt32, '/observe_request', 10)
        self.create_subscription(DrawStatus, '/draw_status', self.on_draw_status, 10)
        self.create_subscription(PatternDetection, '/pattern_detected', self.on_detection, 10)
        self.create_subscription(UInt32, '/ur5/parked', self.on_parked, 10)

        self.state = WAIT_READY
        self.round = 0
        self.current = None
        self.deadline = None
        self.next_start = None
        self.ready_since = None
        self.queue = []
        self.matches = 0
        self.failed_rounds = 0
        self.errors_mm = []
        self.results = []
        self.confusion = collections.defaultdict(collections.Counter)
        self.create_timer(0.2, self.tick)
        self.get_logger().info('coordinator started: %d rounds over %s' % (self.total_rounds, self.patterns))

    # Helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def system_ready(self):
        return (self.req_pub.get_subscription_count() > 0 and self.obs_pub.get_subscription_count() > 0
                and self.count_subscribers('/ur5/observation_ready') > 0)

    def next_label(self):
        if not self.queue:                       # shuffled cycle: every pattern appears equally often
            self.queue = self.patterns[:]
            self.rng.shuffle(self.queue)
        return self.queue.pop()

    def _wait_for(self, state, timeout):
        self.state = state
        self.deadline = self.now() + timeout

    def start_round(self):
        self.round += 1
        req = PatternRequest()
        req.round_id = self.round
        req.label = self.next_label()
        req.size = self.rng.uniform(*self.size_range)
        req.center_x = self.rng.uniform(-self.jitter, self.jitter)
        req.center_y = self.rng.uniform(-self.jitter, self.jitter)
        req.rotation_deg = self.rng.uniform(*self.rot_range)
        self.current = req
        self.req_pub.publish(req)
        self._wait_for(WAIT_DRAW, self.draw_timeout)
        self.get_logger().info('Round %d/%d: request %s size=%.3f m centre=(%.3f, %.3f) m rotation=%.0f deg' % (
            self.round, self.total_rounds, req.label, req.size, req.center_x, req.center_y, req.rotation_deg))

    def record(self, detected, confidence, xy, outcome):
        req = self.current
        err = math.dist(xy, (req.center_x, req.center_y)) * 1000.0 if xy is not None else float('nan')
        self.results.append(Result(self.round, req.label, detected, confidence,
                                   xy[0] if xy else float('nan'), xy[1] if xy else float('nan'), err, outcome))
        self.confusion[req.label][detected] += 1

    def finish_round(self):
        self.next_start = self.now() + self.pause
        self.state = IDLE

    # Callbacks
    def on_draw_status(self, msg):
        if self.state != WAIT_DRAW or msg.round_id != self.round:
            return
        if not msg.success:
            self.failed_rounds += 1
            self.record('DRAW_FAILED', 0.0, None, 'FAILED')
            self.get_logger().error('Round %d: drawing failed (%s) -> counted as a miss' % (self.round, msg.message))
            self.finish_round()
            return
        self.get_logger().info('Round %d: drawing finished (%s), asking the UR5 to observe' % (
            self.round, msg.message))
        self.obs_pub.publish(UInt32(data=self.round))
        self._wait_for(WAIT_DETECT, self.detect_timeout)

    def on_detection(self, msg):
        if self.state != WAIT_DETECT or msg.round_id != self.round:
            return
        req = self.current
        det_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        err = math.dist(det_xy, (req.center_x, req.center_y))
        match = msg.label == req.label
        self.matches += int(match)
        if match:
            self.errors_mm.append(err * 1000.0)
        self.record(msg.label, msg.confidence, det_xy, 'MATCH' if match else 'MISMATCH')
        self.get_logger().info(
            'Round %d: requested=%s detected=%s conf=%.2f center=(%.2f, %.2f) m -> %s (centre error %.1f mm%s)' % (
                self.round, req.label, msg.label, msg.confidence, det_xy[0], det_xy[1],
                'MATCH' if match else 'MISMATCH', err * 1000.0,
                '' if err <= self.pos_tol else ', above tolerance'))
        # A parking timeout logs a warning and lets the next round proceed.
        self._wait_for(WAIT_PARK, self.park_timeout)

    def on_parked(self, msg):
        if self.state == WAIT_PARK and msg.data == self.round:
            self.finish_round()

    # State machine
    def tick(self):
        t = self.now()
        if self.state == WAIT_READY:
            if not self.system_ready():
                self.ready_since = None
                self.get_logger().info('waiting for drawer, UR5 mover and recognizer ...', throttle_duration_sec=5.0)
                return
            self.ready_since = self.ready_since or t
            if t - self.ready_since >= self.start_delay:
                self.start_round()
        elif self.state == IDLE:
            if self.round >= self.total_rounds:
                self.summary()
                self.state = FINISHED
            elif t >= self.next_start:
                self.start_round()
        elif self.state == WAIT_PARK and t > self.deadline:
            self.get_logger().warn('Round %d: UR5 did not report "parked" within %.0f s, continuing' % (
                self.round, self.park_timeout))
            self.finish_round()
        elif self.state in (WAIT_DRAW, WAIT_DETECT) and t > self.deadline:
            self.get_logger().error('Round %d: timeout in state %s -> counted as a miss' % (self.round, self.state))
            self.failed_rounds += 1
            self.record('TIMEOUT', 0.0, None, 'FAILED')
            self.finish_round()

    def summary(self):
        log = self.get_logger()
        acc = 100.0 * self.matches / max(self.round, 1)
        mean_err = sum(self.errors_mm) / len(self.errors_mm) if self.errors_mm else float('nan')
        log.info('=' * 72)
        log.info('%-6s %-10s %-12s %-10s %-9s %s' % ('Round', 'Requested', 'Detected', 'Confidence', 'Error mm',
                                                     'Outcome'))
        for r in self.results:
            log.info('%-6d %-10s %-12s %8.0f %%  %8.1f  %s' % (
                r.round, r.requested, r.detected, r.confidence * 100.0, r.error_mm, r.outcome))
        log.info('SUMMARY: %d/%d rounds matched (%.1f %% accuracy), mean centre error %.1f mm, failed rounds %d' % (
            self.matches, self.round, acc, mean_err, self.failed_rounds))
        for label in sorted(self.confusion):
            log.info('  %-9s -> %s' % (label, dict(self.confusion[label])))
        log.info('=' * 72)


def main(args=None):
    rclpy.init(args=args)
    node = Coordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
