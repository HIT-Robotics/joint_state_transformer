
# joint_state_transformer
<p align="center">
  <img src="docs/logos/autonox_Robotics_Logo.png" height="60" style="margin-right: 40px;">
  <img src="docs/logos/hhn_logo.png" height="80">
</p>


The **joint_state_transformer** computes a valid joint configuration from a minimal set of independent joints using the robot's constraint model. It enables the integration of parallel robots into the ROS ecosystem.

## Features
1. **Joint State Completion**  
   Computes dependent joints from independent ones.  
   Default input/output topic: `/joint_states`

2. **Trajectory Transformation**  
   Transforms incoming trajectories (e.g., from MoveIt2) into the robot's active joint space using continuation steps. Only joint `positions` are transformed (velocities and accelerations are not computed).

## Installation
1. Add `robot_model`, its dependencies, and this repository to your workspace  
2. Build the workspace  
3. Source the setup file  

## Usage
Run the node via the provided launch file. The URDF can be passed via the `robot_description` parameter; otherwise the node waits for the `/robot_description` topic (e.g. from `robot_state_publisher`).

### Parameters
- `max_iterations`  
  Maximum iterations for the Levenberg-Marquardt solver (`solveConstraints`).  
  default: `10`

- `max_init_iterations`  
  Maximum iterations for computing the initial valid closed-loop motion state (`calcValidMotionState`).  
  default: `50`

- `robot_description`  
  Optional raw URDF/ARDF XML string. When empty, the node waits on the `/robot_description` topic.  
  default: `""`

- `robot_description_timeout`  
  Timeout in seconds when waiting for the `/robot_description` topic at startup.  
  default: `30.0`

- `closed_loop_seed.<joint_name>`  
  Optional branch-selection seed joint values overlaid onto `neutralMotionConfiguration()` before computing the initial closed-loop state.  
  default: unset (falls back to neutral configuration)

- `tolerance`  
  Stops the solver when constraint error falls below this value.  
  default: `1e-5`

- `damping`  
  Initial damping passed to `solveConstraints`.  
  default: `1e-6`

- `max_number_continuation_steps`  
  Maximum number of linear continuation steps used when moving between distant joint configurations.  
  default: `5`

- `min_continuation_step_distance`  
  Minimum per-joint distance threshold used to determine how many continuation steps to take.  
  default: `0.05`

- `input_action_name`  
  Source trajectory action (e.g., MoveIt2)  
  default: `~/follow_joint_trajectory` (resolves to `/joint_state_transformer/follow_joint_trajectory` for the default node name)

- `output_action_name`  
  Target action receiving the transformed trajectory
  default: /joint_trajectory_controller/follow_joint_trajectory

- `input_joint_states_topic`  
  Topic with measured joint states  (can be the same as `output_joint_states_topic`)
  default: /joint_states  

- `output_joint_states_topic`  
  Topic publishing computed joint states (used by `robot_state_publisher`)
  default: /joint_states

## Support
Fabian.Finkbeiner@hs-heilbronn.de

## Roadmap
- Integration of URDF extensions into `urdfdom`
- Integration of the joint state completion into a `robot_state_publisher` fork
- Dedicated kinematics solver for trajectory transformation and collision checking

## Acknowledgment
Developed by the Robotics Lab at Heilbronn University of Applied Sciences  

Supported by autonox Robotics GmbH
