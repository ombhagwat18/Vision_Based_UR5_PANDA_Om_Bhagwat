"""Position the UR5 camera above the table and park the arm after detection."""
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt32
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from pattern_interfaces.msg import PatternDetection
from ur5_pattern_vision import ur5_kinematics as kin
from ur5_pattern_vision.geometry import transform_to_matrix


class ObservationMover(Node):
    def __init__(self):
        super().__init__('observation_mover')
        self.declare_parameter('table_frame', 'table')
        self.declare_parameter('base_frame', 'ur5_base_link')
        self.declare_parameter('camera_frame', 'ur5_camera_optical_frame')  # IK tip: the camera looks down
        self.declare_parameter('observe_x', 0.0)             # observation point in the table frame
        self.declare_parameter('observe_y', 0.0)
        self.declare_parameter('observe_height', 0.55)       # camera height above the table [m]
        self.declare_parameter('park_joints', [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])
        self.declare_parameter('max_joint_speed', 0.6)       # rad/s used to size the trajectory time
        self.declare_parameter('robot_description_topic', '/ur5/robot_description')
        self.declare_parameter('joint_states_topic', '/ur5/joint_states')
        self.declare_parameter('action_name', '/ur5/ur5_arm_controller/follow_joint_trajectory')

        gp = self.get_parameter
        self.table_frame = gp('table_frame').value
        self.base_frame = gp('base_frame').value
        self.camera_frame = gp('camera_frame').value
        self.observe_xy = (float(gp('observe_x').value), float(gp('observe_y').value))
        self.height = float(gp('observe_height').value)
        self.park = np.array(gp('park_joints').value, dtype=float)
        self.speed = float(gp('max_joint_speed').value)

        self.chain = None
        self.q_now = None
        self.round_id = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, FollowJointTrajectory, gp('action_name').value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, gp('robot_description_topic').value, self.on_description, latched)
        self.create_subscription(JointState, gp('joint_states_topic').value, self.on_joints, 10)
        self.ready_pub = self.create_publisher(UInt32, '/ur5/observation_ready', 10)
        self.parked_pub = self.create_publisher(UInt32, '/ur5/parked', 10)
        self.create_subscription(UInt32, '/observe_request', self.on_observe, 10)
        self.create_subscription(PatternDetection, '/pattern_detected', self.on_detected, 10)
        self.get_logger().info('observation_mover started (camera %.2f m above table point %s), waiting for %s' % (
            self.height, self.observe_xy, gp('action_name').value))

    # Callbacks
    def on_description(self, msg):
        try:
            self.chain = kin.SerialChain.from_urdf(msg.data, self.base_frame, self.camera_frame)
        except Exception as exc:  # malformed URDF or missing links
            self.get_logger().error('cannot build the UR5 chain %s -> %s: %s' % (
                self.base_frame, self.camera_frame, exc))
            return
        self.get_logger().info('UR5 kinematic chain loaded from the URDF: %s' % ', '.join(self.chain.joint_names))

    def on_joints(self, msg):
        if self.chain is None:
            return
        names = self.chain.joint_names
        if all(n in msg.name for n in names):
            self.q_now = np.array([msg.position[msg.name.index(n)] for n in names])

    def on_observe(self, msg):
        self.round_id = int(msg.data)
        if self.chain is None:
            self.get_logger().error('round %d: no robot_description received yet' % self.round_id)
            return
        if not self.client.server_is_ready():
            self.get_logger().error('round %d: UR5 trajectory controller is not available' % self.round_id)
            return
        target = self.solve_observation_pose()
        if target is None:
            self.get_logger().error('round %d: no IK solution for the observation pose' % self.round_id)
            return
        self.get_logger().info('round %d: moving UR5 to observation pose q=%s' % (
            self.round_id, np.round(target, 3).tolist()))
        self.send(target, self.on_arrived)

    def on_detected(self, msg):
        if self.round_id is None or int(msg.round_id) != self.round_id:
            return
        self.get_logger().info('round %d: detection received, parking the UR5' % self.round_id)
        self.send(self.park, self.on_parked)

    # Helpers
    def solve_observation_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.table_frame, Time())
        except Exception as exc:
            self.get_logger().error('TF %s <- %s unavailable: %s' % (self.base_frame, self.table_frame, exc))
            return None
        t_base_table = transform_to_matrix(tf.transform)
        point = t_base_table @ np.array([self.observe_xy[0], self.observe_xy[1], self.height, 1.0])
        seed = self.q_now if self.q_now is not None else self.park
        self.get_logger().debug('IK target in base frame: %s' % np.round(point[:3], 3).tolist())
        return kin.solve_look_down(self.chain, point[:3], seed)

    def send(self, q_target, on_done):
        q_start = self.q_now if self.q_now is not None else self.park
        duration = float(np.max(np.abs(q_target - q_start)) / self.speed) + 1.0
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.chain.joint_names)
        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in q_target]
        point.velocities = [0.0] * len(q_target)
        secs = int(duration)
        point.time_from_start = Duration(sec=secs, nanosec=int((duration - secs) * 1e9))
        goal.trajectory.points = [point]
        future = self.client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._goal_response(f, on_done))

    def _goal_response(self, future, on_done):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('trajectory goal rejected by the controller')
            return
        handle.get_result_async().add_done_callback(lambda f: self._goal_result(f, on_done))

    def _goal_result(self, future, on_done):
        code = future.result().result.error_code
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error('trajectory finished with error_code=%d' % code)
            return
        if on_done:
            on_done()

    def on_arrived(self):
        self.get_logger().info('round %d: UR5 at observation pose' % self.round_id)
        self.ready_pub.publish(UInt32(data=self.round_id))

    def on_parked(self):
        self.get_logger().info('round %d: UR5 parked' % self.round_id)
        self.parked_pub.publish(UInt32(data=self.round_id))


def main(args=None):
    rclpy.init(args=args)
    node = ObservationMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
