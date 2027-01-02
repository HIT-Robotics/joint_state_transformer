#!/usr/bin/env python3
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.wait_for_message import wait_for_message
from robot_model import RobotModel, calcValidMotionState, solveConstraints
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


class JointStateTransformer(Node):

    def __init__(self):
        super().__init__('joint_state_transformer')
        self._last_stamp = None

        self._declare_parameters()
        self._load_parameters()

        urdf_xml = self._load_robot_description()
        self.robot_model = RobotModel(urdf_xml)
        self._joint_names = np.array(self.robot_model.joint_names)
        self.last_state = self._compute_initial_state()

        self.joint_state_publisher = self.create_publisher(
            JointState, self.output_joint_states_topic, QoSProfile(depth=1, durability=QoSDurabilityPolicy.VOLATILE))

        self.joint_state_subscriber = self.create_subscription(
            JointState,
            self.input_joint_states_topic,
            self.joint_state_callback,
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.VOLATILE))

        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            self.input_action_name,
            self.execute_action_callback)

        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.output_action_name)

        self.get_logger().info(
            f"Parameters: max_iterations={self.max_iter}, tolerance={self.tolerance}, "
            f"damping={self.damping}, max_number_continuation_steps={self.max_number_continuation_steps}, "
            f"min_continuation_step_distance={self.min_continuation_step_distance}")

    def _declare_parameters(self) -> None:
        self.declare_parameter('max_iterations', 10)
        self.declare_parameter('max_init_iterations', 50)
        self.declare_parameter('tolerance', 1e-5)
        self.declare_parameter('damping', 1e-6)
        self.declare_parameter('max_number_continuation_steps', 5)
        self.declare_parameter('min_continuation_step_distance', 0.05)
        self.declare_parameter('input_action_name', '~/follow_joint_trajectory')
        self.declare_parameter('output_action_name', '/joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('input_joint_states_topic', '/joint_states')
        self.declare_parameter('output_joint_states_topic', '/joint_states')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('robot_description_timeout', 30.0)

    def _load_parameters(self) -> None:
        self.max_iter = self.get_parameter('max_iterations').value
        self.max_init_iter = self.get_parameter('max_init_iterations').value
        self.tolerance = self.get_parameter('tolerance').value
        self.damping = self.get_parameter('damping').value
        self.max_number_continuation_steps = max(1, int(self.get_parameter('max_number_continuation_steps').value))
        self.min_continuation_step_distance = max(1e-6, float(self.get_parameter('min_continuation_step_distance').value))
        self.input_action_name = self.get_parameter('input_action_name').value
        self.output_action_name = self.get_parameter('output_action_name').value
        self.input_joint_states_topic = self.get_parameter('input_joint_states_topic').value
        self.output_joint_states_topic = self.get_parameter('output_joint_states_topic').value
        self.robot_description = self.get_parameter('robot_description').value
        self.robot_description_timeout = max(0.0, float(self.get_parameter('robot_description_timeout').value))

    def _load_robot_description(self) -> str:
        if self.robot_description:
            self.get_logger().info("Using robot_description from node parameter.")
            return self.robot_description

        self.get_logger().info(
            f"robot_description parameter empty; waiting for /robot_description "
            f"(timeout {self.robot_description_timeout:.1f}s)..."
        )
        ok, desc_msg = wait_for_message(
            String,
            self,
            '/robot_description',
            qos_profile=QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
            time_to_wait=self.robot_description_timeout,
        )
        if not ok or not desc_msg.data:
            raise RuntimeError("Timed out waiting for /robot_description")
        return desc_msg.data

    def _get_closed_loop_seed(self) -> np.ndarray:
        q0 = self.robot_model.neutralMotionConfiguration()
        applied = 0
        for i, joint_name in enumerate(self._joint_names):
            param_name = f'closed_loop_seed.{joint_name}'
            if not self.has_parameter(param_name):
                param = self.declare_parameter(param_name, Parameter.Type.DOUBLE)
            else:
                param = self.get_parameter_or(param_name, Parameter(param_name))
            if param.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                q0[i] = float(param.value)
                applied += 1

        source = "closed_loop_seed parameters" if applied else "neutral configuration fallback"
        self.get_logger().info(
            f"Computing initial closed-loop state using {source} ({applied} seed joint(s))."
        )
        return q0

    def _compute_initial_state(self) -> np.ndarray:
        q0 = self._get_closed_loop_seed()
        state, success = calcValidMotionState(
            self.robot_model,
            q0=q0,
            tol=self.tolerance,
            num_iterations=self.max_init_iter,
            damping=self.damping,
        )
        if success:
            self.get_logger().info("Successfully computed initial valid closed-loop motion state.")
        else:
            self.get_logger().warn(
                "Failed to converge to an initial valid closed-loop motion state; "
                "using the returned state as fallback seed."
            )
        return state

    def _solve_with_continuation(self, filter_matrix, start_state, target_positions):
        """
        Solve loop constraints from start_state to target_positions using linear continuation.

        Uses filter_matrix (from JointManager.getFilterMatrix) rather than a boolean mask because
        incoming joint messages/trajectories may list joints in a different order than robot_model's
        internal Pinocchio order. The matrix rows match the incoming joint order, so:
          - filter_matrix @ q extracts the controlled joints in target_positions order,
          - q += filter_matrix.T @ (v - filter_matrix @ q) writes them back without permuting, and
          - filter_matrix.sum(axis=0) derives the binary mask for solveConstraints.
        """
        mask_int = filter_matrix.sum(axis=0).astype(np.int32)
        q_start = filter_matrix @ start_state
        q_target = np.asarray(target_positions, dtype=float)
        max_delta = float(np.max(np.abs(q_target - q_start)))
        n_steps = max(1, min(self.max_number_continuation_steps, int(np.ceil(max_delta / self.min_continuation_step_distance))))

        step_state = start_state.copy()
        result = step_state
        success = False
        for alpha in np.linspace(1.0 / n_steps, 1.0, n_steps):
            q_interp = q_start + alpha * (q_target - q_start)
            step_state += filter_matrix.T @ (q_interp - filter_matrix @ step_state)
            step_result, step_ok = solveConstraints(
                self.robot_model, mask_int, step_state,
                tol=self.tolerance, max_iterations=self.max_iter, damping=self.damping)
            if not step_ok:
                return step_result, False
            step_state = step_result
            result = step_result
            success = True
        return result, success

    def joint_state_callback(self, msg: JointState) -> None:
        # check if message is valid for transformation
        if msg.header.stamp == self._last_stamp:
            return

        self.get_logger().debug(f"Received joint state: {msg.name}")

        try:
            filter_matrix = self.robot_model.joints.getFilterMatrix(msg.name)
        except Exception as e:
            self.get_logger().error(f"Failed to get filter matrix for joints {msg.name}: {e}")
            return

        if len(msg.position) != filter_matrix.shape[0]:
            self.get_logger().error(f"Message position length ({len(msg.position)}) does not match filter rows ({filter_matrix.shape[0]})")
            return

        result, success = self._solve_with_continuation(filter_matrix, self.last_state, msg.position)

        if not success:
            self.get_logger().warn("Levenberg-Marquardt failed to converge for given positions")
            return

        self.last_state = result
        self._last_stamp = msg.header.stamp

        ret_msg = JointState()
        ret_msg.header = msg.header
        ret_msg.name = list(self._joint_names)
        ret_msg.position = self.last_state.tolist()
        self.joint_state_publisher.publish(ret_msg)

    def _transform_trajectory(self, input_trajectory, filter_matrix):
        active_mask = self.robot_model.joints.active_joints.astype(bool)
        output_trajectory = input_trajectory.__class__()
        output_trajectory.header = input_trajectory.header
        output_trajectory.joint_names = list(self._joint_names[active_mask])

        current_state = self.last_state.copy()
        self.get_logger().info(f"Transforming {len(input_trajectory.points)} points...")
        for point in input_trajectory.points:
            result, success = self._solve_with_continuation(filter_matrix, current_state, point.positions)
            if not success:
                self.get_logger().error("Levenberg-Marquardt failed to converge during trajectory transformation")
                return None

            current_state = result
            new_point = JointTrajectoryPoint()
            new_point.positions = list(current_state[active_mask])
            new_point.time_from_start = point.time_from_start
            # Note: Velocities and accelerations are not transformed as it requires Jacobian calculations.
            output_trajectory.points.append(new_point)

        return output_trajectory

    async def execute_action_callback(self, goal_handle):
        self.get_logger().info('Executing trajectory transformation goal...')

        goal = goal_handle.request
        input_trajectory = goal.trajectory

        try:
            filter_matrix = self.robot_model.joints.getFilterMatrix(input_trajectory.joint_names)
        except Exception as e:
            self.get_logger().error(f"Failed to get filter matrix for joints {input_trajectory.joint_names}: {e}")
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        output_trajectory = self._transform_trajectory(input_trajectory, filter_matrix)
        if output_trajectory is None:
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        # Forward to target controller
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Target action server not available')
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        forward_goal = FollowJointTrajectory.Goal()
        forward_goal.trajectory = output_trajectory
        forward_goal.multi_dof_trajectory = goal.multi_dof_trajectory
        forward_goal.path_tolerance = goal.path_tolerance
        forward_goal.goal_tolerance = goal.goal_tolerance
        forward_goal.goal_time_tolerance = goal.goal_time_tolerance

        self.get_logger().info('Forwarding transformed trajectory to target controller...')
        send_goal_future = self.action_client.send_goal_async(
            forward_goal,
            feedback_callback=lambda feedback: goal_handle.publish_feedback(feedback.feedback))

        # Wait for goal response
        forward_goal_handle = await send_goal_future
        if not forward_goal_handle.accepted:
            self.get_logger().error('Target controller rejected the goal')
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        # Wait for result
        get_result_future = forward_goal_handle.get_result_async()
        result = await get_result_future

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Target controller succeeded')
            goal_handle.succeed()
        elif result.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('Target controller canceled')
            goal_handle.canceled()
        else:
            self.get_logger().info(f'Target controller failed with status {result.status}')
            goal_handle.abort()

        return result.result


def main(args=None):
    rclpy.init(args=args)

    joint_state_transformer = JointStateTransformer()

    try:
        rclpy.spin(joint_state_transformer)
    except KeyboardInterrupt:
        pass

    joint_state_transformer.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
