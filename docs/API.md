# parallel_multigoal_planner API reference

This page is generated from the Doxygen comments in the source code. To browse the same
documentation as HTML, run `doxygen Doxyfile` in the repository folder and open
`doxygen/html/index.html`.

It covers the C++ classes and functions and the scripts. The ROS interface of the nodes
(actions, services, topics and parameters) is described in the [README](../README.md).

## Contents

- [`include/parallel_multigoal_planner/goal_set_builder.hpp`](#includeparallel_multigoal_plannergoal_set_builderhpp)
  - [`parallel_multigoal_planner::GoalSetBuilder`](#class-parallel_multigoal_plannergoalsetbuilder)
- [`include/parallel_multigoal_planner/joint_order_utils.hpp`](#includeparallel_multigoal_plannerjoint_order_utilshpp)
- [`include/parallel_multigoal_planner/multigoal_planning_pipeline.hpp`](#includeparallel_multigoal_plannermultigoal_planning_pipelinehpp)
  - [`parallel_multigoal_planner::PlanningContext`](#struct-parallel_multigoal_plannerplanningcontext)
  - [`parallel_multigoal_planner::PlanningHooks`](#struct-parallel_multigoal_plannerplanninghooks)
  - [`parallel_multigoal_planner::PlanningResult`](#struct-parallel_multigoal_plannerplanningresult)
  - [`parallel_multigoal_planner::MultigoalPlanningPipeline`](#class-parallel_multigoal_plannermultigoalplanningpipeline)
- [`include/parallel_multigoal_planner/parallel_multigoal_planner_action_server.hpp`](#includeparallel_multigoal_plannerparallel_multigoal_planner_action_serverhpp)
  - [`parallel_multigoal_planner::ParallelMultigoalPlannerActionServer`](#class-parallel_multigoal_plannerparallelmultigoalplanneractionserver)
- [Scripts](#scripts)

## include/parallel_multigoal_planner/goal_set_builder.hpp

### class `parallel_multigoal_planner::GoalSetBuilder`

Turns the (Cartesian XOR joint-space) elements of a moveit_msgs/Constraints[] goal_constraints array into a flat set of candidate joint-space goal configurations for MultigoalSolver.

For a Cartesian element (position_constraints + orientation_constraints):

1. calls ik_solver's get_task_redundant_ik_array to get IK solutions,
2. keeps only the collision-free ones, using the planner's own collision checker (local MoveIt planning scene),
3. adds the survivors to the candidate set. For a joint-space element (joint_constraints): the configuration is added directly, no IK/collision check performed (mirrt_star validates it itself when the goal is registered with the solver).

All ik_solver service calls are synchronous (blocking) from the caller's point of view, but are implemented with async_send_request()+future.wait_for() so they never spin an executor themselves: the caller must ensure the node is being spun by an executor on a different thread while this class is used.

#### Public functions

##### `GoalSetBuilder`

```cpp
GoalSetBuilder(rclcpp::Client< ik_solver_msgs::srv::GetBound >::SharedPtr bounds_client, rclcpp::Client< ik_solver_msgs::srv::GetIkArray >::SharedPtr ik_client, const graph::core::LoggerPtr &logger, double service_timeout_s=5.0)
```

Constructor.

**Parameters:**

- `bounds_client`: Client of the ik_solver `get_bounds` service.
- `ik_client`: Client of the ik_solver `get_ik_array` service.
- `logger`: Logger.
- `service_timeout_s`: Timeout of each service call [s].

##### `fetchJointModel`

```cpp
bool fetchJointModel(std::vector< std::string > &joint_names, Eigen::VectorXd &lower_bound, Eigen::VectorXd &upper_bound, std::string &error)
```

Query ik_solver's get_bounds service for the canonical joint set (names + position bounds) that defines the search space ordering used throughout the planner.

##### `buildGoalConfigurations`

```cpp
bool buildGoalConfigurations(const std::vector< moveit_msgs::msg::Constraints > &goal_constraints, const std::vector< std::string > &canonical_joint_names, const graph::core::CollisionCheckerPtr &checker, std::vector< Eigen::VectorXd > &goal_configurations, std::string &error)
```

Build the candidate joint-space goal set for one goal_constraints array, in `canonical_joint_names` order. IK solutions are filtered with `checker`, which must use the same joint order.

**Returns:** false only on a hard error (e.g. malformed constraints, service unavailable); an element that legitimately yields zero candidates (e.g. unreachable Cartesian target) is not an error, it simply contributes nothing to `goal_configurations`.

## include/parallel_multigoal_planner/joint_order_utils.hpp

### Free functions and types

#### `reorderByJointName`

```cpp
bool reorderByJointName(const std::vector< std::string > &names, const std::vector< double > &values, const std::vector< std::string > &canonical_order, Eigen::VectorXd &out, std::string &error)
```

Reorder a (names, values) pair into the given canonical joint order.

**Returns:** false (with `error` populated) if any canonical joint is missing from `names`.

## include/parallel_multigoal_planner/multigoal_planning_pipeline.hpp

### struct `parallel_multigoal_planner::PlanningContext`

Data of one planning request, available to the hooks: `request`, `verbose`, `joint_names` (planner joint order), `lower_bound`, `upper_bound`, `start_q`, `scene` (snapshot of the planning scene), `allowed_time` [s], `logger`.

### struct `parallel_multigoal_planner::PlanningHooks`

Optional customization points of `MultigoalPlanningPipeline::plan()`, set per request. An empty `std::function` keeps the default behaviour. Since the hooks are given to each `plan()` call, they can capture per-request data and are safe with concurrent requests.

| Hook | Called | Default |
|---|---|---|
| `on_start(ctx, error_code, error) -> bool` | once the start is known and collision-free, before building the goal set; return false to abort with `error_code` | none |
| `make_checker(ctx, base) -> CollisionCheckerPtr` | after `on_start`; the result is used for goal filtering and by the solver | the MoveIt checker `base` |
| `make_sampler(ctx) -> SamplerPtr` | before creating the solver | `UniformSampler` on the joint bounds |
| `make_solver(ctx, metrics, checker, sampler, goal_cost_fcn) -> shared_ptr<MultigoalSolver>` | the solver is then configured with the `mirrt_star.` parameters | `MultigoalSolver` |
| `post_process(ctx, checker, metrics, solution) -> PathPtr` | on success, before the conversion to a trajectory | none |

### struct `parallel_multigoal_planner::PlanningResult`

Outcome of `plan()`: `response` (error code SUCCESS on success), `canceled`, `solution`, `stop_reason`, `iterations`, `improvements`, `planning_time`, `first_solution_time`, `min/max/average_iteration_time` [s], `utopia`, `candidate_goals`, `registered_goals`.

### class `parallel_multigoal_planner::MultigoalPlanningPipeline`

Per-request multi-goal planning with MI-RRT*, independent of the action interface. `plan()` runs the whole pipeline of a `moveit_msgs/MotionPlanRequest`:

1. Takes the joint set of request.group_name from the MoveIt robot model, and the joint bounds from ik_solver's get_bounds (cached after the first call).
2. Fetches the current planning scene from move_group (`get_planning_scene`), adds `collision_padding` to the group links and builds a local `graph::collision_check::ParallelMoveitCollisionChecker` on it.
3. Checks the start state, then turns every element of request.goal_constraints into zero or more candidate joint-space goal configurations via `GoalSetBuilder`.
4. Feeds the candidate set to a `graph::mirrt_star::MultigoalSolver` and drives its update() loop, so that cancellation and feedback work, refining after the first solution until the utopia threshold, the time budget, or `max_refine_time`.
5. Converts the resulting path into a MotionPlanResponse.

`plan()` can be called concurrently from several threads.

```cpp
MultigoalPlanningPipeline(const rclcpp::Node::SharedPtr &node, const graph::core::LoggerPtr &logger)
```

Declare the parameters, load the robot model and create the service clients. Parameters: `ik_solver_ns` ("ik_solver"), `planning_scene_service` ("/get_planning_scene"), `service_timeout_s` (5.0), `default_allowed_planning_time` (5.0), `direct_connect_time` (0.2), `max_iterations` (1000000), `feedback_period_iterations` (200), `waypoint_dt_s` (0.5), `checker_resolution` (0.02), `checker_threads` (4), `collision_padding` (0.0 m, read at every request), `max_refine_time` (-1.0, read at every request). The mirrt* parameters are the node parameters under `mirrt_star.`, read at every request. The node must not be added to an executor yet, and must be spun on another thread while `plan()` runs.

**Throws:** std::runtime_error if the robot model cannot be loaded.

```cpp
PlanningResult plan(const moveit_msgs::msg::MotionPlanRequest &req, bool verbose, const FeedbackFcn &feedback, const CancelFcn &is_canceling, const PlanningHooks &hooks=PlanningHooks()) const
```

Plan for one request. `feedback(status, progress)` and `is_canceling()` may be empty. On failure the response carries the error code; on cancellation `canceled` is true and the code is PREEMPTED.

| Other function | Description |
|---|---|
| `static MotionPlanResponse errorResponse(const MotionPlanRequest &req, int32_t error_code)` | Response with an error code and no trajectory. |
| `robotModel()`, `node()`, `graphLogger()` | Accessors. |

## include/parallel_multigoal_planner/parallel_multigoal_planner_action_server.hpp

### class `parallel_multigoal_planner::ParallelMultigoalPlannerActionServer`

Action server for parallel_multigoal_planner_msgs/action/ParallelMultigoalPlan.

Each accepted goal is executed on its own detached thread (see handle_accepted()) by `MultigoalPlanningPipeline::plan()` (see above), with feedback publishing and cancellation.

#### Public types

##### `Action`

```cpp
using parallel_multigoal_planner::ParallelMultigoalPlannerActionServer::Action = parallel_multigoal_planner_msgs::action::ParallelMultigoalPlan
```

##### `GoalHandle`

```cpp
using parallel_multigoal_planner::ParallelMultigoalPlannerActionServer::GoalHandle = rclcpp_action::ServerGoalHandle<Action>
```

#### Public functions

##### `ParallelMultigoalPlannerActionServer`

```cpp
ParallelMultigoalPlannerActionServer(const rclcpp::Node::SharedPtr &node)
```

Create the planning pipeline and start the action server. The parameters are those of `MultigoalPlanningPipeline`. See `docs/05-tuning-and-parameters.md`.

**Parameters:**

- `node`: Node used for parameters, clients and the action server. It must not be added to an executor yet: the robot model is loaded in the constructor.

**Throws:** std::runtime_error if the robot model cannot be loaded.

## Scripts

### `scripts/test_display_planned_path.py`

```
Smoke-test / demo node for parallel_multigoal_planner.

What it does, every iteration:

  1. Reads the robot's *actual* joint state off a `sensor_msgs/JointState`
     topic (default `/joint_states`).
  2. Asks `ik_solver` (via `~get_bounds` + `~get_frames` + `~get_fk`) for the
     canonical joint order, its base/tip frame, and the current end-effector
     pose (forward kinematics of the state read in step 1).
  3. Builds `num_goals` alternative Cartesian goals arranged on a horizontal
     circle of radius `radius` around that current pose (same orientation,
     same frame) -- i.e. "targets around the current state".
  4. Sends a `ParallelMultigoalPlan` goal (start = actual state, goals = the
     circle) to `/parallel_multigoal_plan` and waits for the result.
  5. On success, wraps the returned trajectory in a
     `moveit_msgs/DisplayTrajectory` and publishes it on
     `/display_planned_path` so RViz's `MotionPlanning` display (Displays ->
     Add -> moveit_ros_visualization/MotionPlanning, "Trajectory Topic" =
     `display_planned_path`) shows/animates it.

This only *plans*, it never sends anything to a controller -- the robot
never actually moves, so re-running it repeatedly is harmless.

Requires, already running: MoveIt-ish `robot_description`, `ik_solver`,
`move_group` (`/get_planning_scene`) and `parallel_multigoal_planner` -- see docs/01-quickstart.md in this package.

Usage
-----
    ros2 run parallel_multigoal_planner test_display_planned_path.py \\
        --ros-args -p ik_solver_ns:=solver1 -p radius:=0.15 -p num_goals:=6

All parameters (with defaults) are listed in `_declare_parameters()` below.
Pass `-p iterations:=1` for a single plan-and-display shot (the node keeps
spinning afterwards so RViz can still receive the latched last trajectory
message; Ctrl-C to exit).
```
