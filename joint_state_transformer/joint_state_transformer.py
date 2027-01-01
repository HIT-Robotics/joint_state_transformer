#!/usr/bin/env python3
from robot_model import RobotModel, calcValidMotionState, solveConstraints
import rclpy
from rclpy.qos import QoSProfile
from rclpy.qos import QoSDurabilityPolicy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from control_msgs.action import FollowJointTrajectory
from action_msgs.msg import GoalStatus
from trajectory_msgs.msg import JointTrajectoryPoint
import numpy as np

class JointStateTransformer(Node):

    def __init__(self):
        qos_robot_description = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        qos_joint_state = QoSProfile(depth=1, durability=QoSDurabilityPolicy.VOLATILE)
        super().__init__('joint_state_transformer')
        self.robot_model = None
        self.last_state = None
        self._joint_names = None
        self._last_stamp = None
        
        self.robot_description_subscription = self.create_subscription(
            String,
            '/robot_description',
            self.robot_description_callback,
            qos_robot_description)
        
        self.declare_parameter('max_iterations', 100)
        self.declare_parameter('tolerance', 1e-5)
        self.declare_parameter('damping', 1e-6)
        self.declare_parameter('max_number_continuation_steps', 5)
        self.declare_parameter('min_continuation_step_distance', 0.05)
        self.declare_parameter('input_action_name', '~/follow_joint_trajectory')
        self.declare_parameter('output_action_name', '/joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('input_joint_states_topic', '/joint_states')
        self.declare_parameter('output_joint_states_topic', '/joint_states')

        self.max_iter = self.get_parameter('max_iterations').value
        self.tolerance = self.get_parameter('tolerance').value
        self.damping = self.get_parameter('damping').value
        self.max_number_continuation_steps = max(1, int(self.get_parameter('max_number_continuation_steps').value))
        self.min_continuation_step_distance = max(1e-6, float(self.get_parameter('min_continuation_step_distance').value))

        self.joint_state_publisher = self.create_publisher(JointState, self.get_parameter('output_joint_states_topic').value, qos_joint_state)

        self.joint_state_subscriber = self.create_subscription(
            JointState,
            self.get_parameter('input_joint_states_topic').value,
            self.joint_state_callback,
            qos_joint_state)

        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            self.get_parameter('input_action_name').value,
            self.execute_action_callback)
        
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.get_parameter('output_action_name').value)
        
        self.get_logger().info(
            f"Parameters: max_iterations={self.max_iter}, tolerance={self.tolerance}, "
            f"damping={self.damping}, max_number_continuation_steps={self.max_number_continuation_steps}, "
            f"min_continuation_step_distance={self.min_continuation_step_distance}")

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

    def robot_description_callback(self, msg:String)->None:
        # prevent multiple initializations
        if self.initialized:
            return
        self.robot_model = RobotModel(msg.data)
        self._joint_names = np.array(self.robot_model.joint_names)
        
        self.last_state, success = calcValidMotionState(self.robot_model, tol=self.tolerance, num_iterations=self.max_iter)
        if success:
            self.get_logger().info("Successfully computed initial valid closed-loop motion state.")
        else:
            self.get_logger().warn(
                "Failed to converge to an initial valid closed-loop motion state; "
                "using the returned state as fallback seed."
            )
            

    def joint_state_callback(self, msg:JointState)->None:
        if not self.initialized:
            return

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
            self.get_logger().warn(f"Levenberg-Marquardt failed to converge for given positions")
            return
            
        self.last_state = result
        self._last_stamp = msg.header.stamp
        
        ret_msg = JointState()
        ret_msg.header = msg.header
        ret_msg.name = list(self._joint_names)
        ret_msg.position = self.last_state.tolist()
        self.joint_state_publisher.publish(ret_msg)
        
    async def execute_action_callback(self, goal_handle):
        self.get_logger().info('Executing trajectory transformation goal...')
        
        if not self.initialized:
            self.get_logger().error('Robot model not initialized')
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        goal = goal_handle.request
        input_trajectory = goal.trajectory
        
        try:
            filter_matrix = self.robot_model.joints.getFilterMatrix(input_trajectory.joint_names)
        except Exception as e:
            self.get_logger().error(f"Failed to get filter matrix for joints {input_trajectory.joint_names}: {e}")
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        active_mask = self.robot_model.joints.active_joints.astype(bool)
        active_joint_names = list(self._joint_names[active_mask])
        
        output_trajectory = input_trajectory.__class__()
        output_trajectory.header = input_trajectory.header
        output_trajectory.joint_names = active_joint_names
        
        current_state = self.last_state.copy()

        self.get_logger().info(f"Transforming {len(input_trajectory.points)} points...")
        for point in input_trajectory.points:
            result, success = self._solve_with_continuation(filter_matrix, current_state, point.positions)
            
            if not success:
                self.get_logger().error(f"Levenberg-Marquardt failed to converge during trajectory transformation")
                goal_handle.abort() 
                return FollowJointTrajectory.Result()
            
            current_state = result
            new_point = JointTrajectoryPoint()
            new_point.positions = list(current_state[active_mask])
            new_point.time_from_start = point.time_from_start
            # Note: Velocities and accelerations are not transformed as it requires Jacobian calculations.
            output_trajectory.points.append(new_point)
            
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
        

    @property
    def initialized(self)->bool:
        return self.robot_model is not None



def main(args=None):
    # get description
    rclpy.init(args=args)

    joint_state_transformer = JointStateTransformer()

    try:
        rclpy.spin(joint_state_transformer)
    except KeyboardInterrupt:
        pass

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    joint_state_transformer.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
