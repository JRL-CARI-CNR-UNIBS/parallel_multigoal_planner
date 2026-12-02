#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <ik_solver_msgs/srv/get_bound.hpp>
#include <ik_solver_msgs/srv/get_ik_array.hpp>

#include <sensor_msgs/msg/joint_state.hpp>
#include <moveit_msgs/msg/motion_plan_request.hpp>
#include <moveit_msgs/msg/motion_plan_response.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>

#if __has_include(<moveit/planning_scene/planning_scene.hpp>)
#include <moveit/planning_scene/planning_scene.hpp>  // MoveIt >= Jazzy
#else
#include <moveit/planning_scene/planning_scene.h>  // MoveIt Humble
#endif
#if __has_include(<moveit/robot_model_loader/robot_model_loader.hpp>)
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#else
#include <moveit/robot_model_loader/robot_model_loader.h>
#endif

#include <graph_core/graph/path.h>
#include <graph_core/samplers/sampler_base.h>
#include <graph_core/metrics/metrics_base.h>
#include <graph_core/metrics/goal_cost_function_base.h>
#include <mirrt_star/solvers/mirrt_star.h>

#include <parallel_multigoal_planner/goal_set_builder.hpp>

namespace parallel_multigoal_planner
{

/**
 * @brief Data of one planning request, available to the hooks of MultigoalPlanningPipeline.
 */
struct PlanningContext
{
  const moveit_msgs::msg::MotionPlanRequest* request = nullptr;  ///< The request.
  bool verbose = false;  ///< Verbose flag of the request.
  std::vector<std::string> joint_names;  ///< Active joints of the group (planner joint order).
  Eigen::VectorXd lower_bound;  ///< Joint lower bounds, in @c joint_names order.
  Eigen::VectorXd upper_bound;  ///< Joint upper bounds, in @c joint_names order.
  Eigen::VectorXd start_q;  ///< Start configuration, in @c joint_names order.
  planning_scene::PlanningScenePtr scene;  ///< Snapshot of the planning scene used for this request.
  double allowed_time = 0.0;  ///< Planning time budget [s].
  graph::core::LoggerPtr logger;  ///< graph_core logger.
};

/**
 * @brief Optional customization points of MultigoalPlanningPipeline::plan(), set per request.
 *
 * Every hook is optional: an empty std::function keeps the default behaviour. Since the hooks are
 * given to each plan() call, they can capture per-request data (e.g. the constraints of an action
 * goal) and are safe with concurrent requests.
 */
struct PlanningHooks
{
  /**
   * @brief Called once the start configuration is known and collision-free, before building the goal set.
   * Return false to abort, setting @p error_code (moveit_msgs::msg::MoveItErrorCodes) and @p error.
   */
  std::function<bool(const PlanningContext& ctx, int32_t& error_code, std::string& error)> on_start;

  /**
   * @brief Wrap or replace the collision checker (default: the in-process MoveIt checker @p base).
   * The returned checker is used for the start check, to filter the IK goals, and by the solver.
   */
  std::function<graph::core::CollisionCheckerPtr(const PlanningContext& ctx,
                                                 const graph::core::CollisionCheckerPtr& base)>
      make_checker;

  /**
   * @brief Create the sampler given to the solver (default: graph::core::UniformSampler on the joint bounds).
   */
  std::function<graph::core::SamplerPtr(const PlanningContext& ctx)> make_sampler;

  /**
   * @brief Create the solver (default: graph::mirrt_star::MultigoalSolver). It is configured by the pipeline.
   */
  std::function<std::shared_ptr<graph::mirrt_star::MultigoalSolver>(
      const PlanningContext& ctx, const graph::core::MetricsPtr& metrics, const graph::core::CollisionCheckerPtr& checker,
      const graph::core::SamplerPtr& sampler, const graph::core::GoalCostFunctionPtr& goal_cost_fcn)>
      make_solver;

  /**
   * @brief Post-process the solution before it is converted to a trajectory (e.g. a local optimizer).
   * Called only on success; return the path to use.
   */
  std::function<graph::core::PathPtr(const PlanningContext& ctx, const graph::core::CollisionCheckerPtr& checker,
                                     const graph::core::MetricsPtr& metrics, const graph::core::PathPtr& solution)>
      post_process;
};

/**
 * @brief Outcome of MultigoalPlanningPipeline::plan().
 */
struct PlanningResult
{
  moveit_msgs::msg::MotionPlanResponse response;  ///< Response; error_code SUCCESS on success.
  bool canceled = false;  ///< True if the request was canceled (response error code PREEMPTED).
  graph::core::PathPtr solution;  ///< Solution path (nullptr on failure).
  std::string stop_reason;  ///< Why the planning loop stopped.
  unsigned int iterations = 0;  ///< Number of solver update() calls.
  unsigned int improvements = 0;  ///< Number of improvements of the best cost.
  double planning_time = 0.0;  ///< Duration of the planning loop [s].
  double first_solution_time = -1.0;  ///< Time of the first solution [s] (-1: none).
  double min_iteration_time = 0.0;  ///< Shortest update() [s].
  double max_iteration_time = 0.0;  ///< Longest update() [s].
  double average_iteration_time = 0.0;  ///< Average update() [s].
  double utopia = 0.0;  ///< Lowest straight-line distance from the start to a registered goal.
  size_t candidate_goals = 0;  ///< Goal configurations built from goal_constraints.
  unsigned int registered_goals = 0;  ///< Goal configurations accepted by the solver.
};

/**
 * @brief Per-request multi-goal planning with MI-RRT*, independent of the action interface.
 *
 * plan() runs the whole pipeline of a moveit_msgs/MotionPlanRequest:
 *  1. Takes the joint set of request.group_name from the MoveIt robot model, and the joint bounds
 *     from ik_solver's get_bounds (cached after the first call).
 *  2. Fetches the current planning scene from move_group (@c get_planning_scene), adds
 *     @c collision_padding to the group links and builds a local
 *     graph::collision_check::ParallelMoveitCollisionChecker on it.
 *  3. Checks the start state, then turns every element of request.goal_constraints into zero or
 *     more candidate joint-space goal configurations via GoalSetBuilder.
 *  4. Feeds the candidate set to a graph::mirrt_star::MultigoalSolver and drives its update()
 *     loop, so that cancellation and feedback work, refining after the first solution until the
 *     utopia threshold, the time budget, or @c max_refine_time.
 *  5. Converts the resulting path into a MotionPlanResponse.
 *
 * PlanningHooks let a caller customize checker, sampler, solver and post-processing.
 * plan() can be called concurrently from several threads.
 */
class MultigoalPlanningPipeline
{
public:
  /// Prefix of the node parameters passed to the mirrt* solver.
  static constexpr const char* kMirrtStarPrefix = "mirrt_star";

  /** Feedback callback: status and progress in [0, 1]. */
  using FeedbackFcn = std::function<void(const std::string& status, float progress)>;
  /** Returns true when the request must be canceled. */
  using CancelFcn = std::function<bool()>;

  /**
   * @brief Declare the parameters, load the robot model and create the service clients.
   *
   * Parameters: @c ik_solver_ns ("ik_solver"), @c planning_scene_service ("/get_planning_scene"),
   * @c service_timeout_s (5.0), @c default_allowed_planning_time (5.0), @c direct_connect_time (0.2),
   * @c max_iterations (1000000), @c feedback_period_iterations (200), @c waypoint_dt_s (0.5),
   * @c checker_resolution (0.02), @c checker_threads (4), @c collision_padding (0.0 m, added to the group links;
   * read at every request), @c max_refine_time (-1.0: refine until allowed_planning_time or the utopia
   * threshold; 0: return the first solution; read at every request).
   * The parameters of the mirrt* solver are the node parameters under @c mirrt_star. (e.g.
   * @c mirrt_star.max_distance); they are read at every request.
   * @param node Node used for parameters and clients. It must not be added to an executor yet:
   * the robot model is loaded in the constructor. It must be spun by an executor on another thread
   * while plan() runs (service calls wait on futures).
   * @param logger graph_core logger passed to the checker and the solver.
   * @throw std::runtime_error if the robot model cannot be loaded.
   */
  MultigoalPlanningPipeline(const rclcpp::Node::SharedPtr& node, const graph::core::LoggerPtr& logger);

  virtual ~MultigoalPlanningPipeline() = default;

  /**
   * @brief Plan for one request (see the class description).
   * @param req Motion plan request.
   * @param verbose Print a summary of the goal set and of the solution.
   * @param feedback Feedback callback (may be empty).
   * @param is_canceling Cancellation callback, checked at every iteration (may be empty).
   * @param hooks Customization points (all optional).
   * @return The outcome; on failure the response carries the error code.
   */
  PlanningResult plan(const moveit_msgs::msg::MotionPlanRequest& req, bool verbose, const FeedbackFcn& feedback,
                      const CancelFcn& is_canceling, const PlanningHooks& hooks = PlanningHooks()) const;

  /**
   * @brief Build a MotionPlanResponse with an error code and no trajectory.
   * @param req Original request.
   * @param error_code moveit_msgs::msg::MoveItErrorCodes value.
   * @return Response.
   */
  static moveit_msgs::msg::MotionPlanResponse errorResponse(const moveit_msgs::msg::MotionPlanRequest& req,
                                                             int32_t error_code);

  /** The robot model loaded from robot_description. */
  const moveit::core::RobotModelConstPtr& robotModel() const { return robot_model_; }

  /** The node. */
  const rclcpp::Node::SharedPtr& node() const { return node_; }

  /** The graph_core logger. */
  const graph::core::LoggerPtr& graphLogger() const { return logger_; }

protected:
  /**
   * @brief Read joint names and bounds from ik_solver the first time they are needed.
   * @param[out] error Error message.
   * @return False if the ik_solver bounds service is not available.
   */
  bool ensureIkBounds(std::string& error) const;

  /**
   * @brief Get the active joints of a planning group, with their bounds from ik_solver.
   * @param group_name MoveIt planning group.
   * @param[out] joint_names Active joints of the group (order used by the planner and the collision checker).
   * @param[out] lower_bound Lower bounds, in @p joint_names order.
   * @param[out] upper_bound Upper bounds, in @p joint_names order.
   * @param[out] error Error message.
   * @return False if the group does not exist or ik_solver does not provide bounds for one of its joints.
   */
  bool resolveGroup(const std::string& group_name, std::vector<std::string>& joint_names,
                    Eigen::VectorXd& lower_bound, Eigen::VectorXd& upper_bound, std::string& error) const;

  /**
   * @brief Build a planning scene from the current move_group scene.
   * @param[out] scene New planning scene.
   * @param[out] error Error message.
   * @return False if the planning scene service is not available or the scene cannot be applied.
   */
  bool fetchPlanningScene(planning_scene::PlanningScenePtr& scene, std::string& error) const;

  /**
   * @brief Extract the joint positions of a JointState in a given joint order.
   * @param js Joint state.
   * @param joint_order Wanted order.
   * @param[out] ok False if a joint is missing.
   * @param[out] error Error message.
   * @return Joint positions.
   */
  static Eigen::VectorXd vectorFromJointState(const sensor_msgs::msg::JointState& js,
                                              const std::vector<std::string>& joint_order, bool& ok,
                                              std::string& error);

  /**
   * @brief Convert the solution path to a MotionPlanResponse (waypoints spaced by @c waypoint_dt_s).
   * @param req Original request.
   * @param joint_names Joint order of the path.
   * @param start_q Start configuration.
   * @param solution Solution path.
   * @param planning_time Planning time [s].
   * @return Response with error code SUCCESS.
   */
  moveit_msgs::msg::MotionPlanResponse pathToMotionPlanResponse(const moveit_msgs::msg::MotionPlanRequest& req,
                                                                 const std::vector<std::string>& joint_names,
                                                                 const Eigen::VectorXd& start_q,
                                                                 const graph::core::PathPtr& solution,
                                                                 double planning_time) const;

  rclcpp::Node::SharedPtr node_;

  // Dedicated callback groups so service responses are never stuck behind
  // the action server's own goal/cancel callbacks (or each other).
  rclcpp::CallbackGroup::SharedPtr cb_group_bounds_;
  rclcpp::CallbackGroup::SharedPtr cb_group_ik_;
  rclcpp::CallbackGroup::SharedPtr cb_group_scene_;

  rclcpp::Client<ik_solver_msgs::srv::GetBound>::SharedPtr bounds_client_;
  rclcpp::Client<ik_solver_msgs::srv::GetIkArray>::SharedPtr ik_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;

  std::unique_ptr<GoalSetBuilder> goal_builder_;

  /// Logger passed to graph_core / mirrt*.
  graph::core::LoggerPtr logger_;

  // Robot model, loaded once from robot_description.
  std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
  moveit::core::RobotModelConstPtr robot_model_;

  // Joint bounds from ik_solver (its own joint order), lazily fetched on first use.
  mutable std::mutex ik_bounds_mtx_;
  mutable bool ik_bounds_ready_ = false;
  mutable std::vector<std::string> ik_joint_names_;
  mutable std::vector<double> ik_lower_bound_;
  mutable std::vector<double> ik_upper_bound_;

  // Parameters
  double service_timeout_s_;
  double default_allowed_planning_time_;
  double direct_connect_time_;
  unsigned int max_iterations_;
  unsigned int feedback_period_iterations_;
  double waypoint_dt_s_;
  double checker_resolution_;
  int checker_threads_;
};

}  // namespace parallel_multigoal_planner
