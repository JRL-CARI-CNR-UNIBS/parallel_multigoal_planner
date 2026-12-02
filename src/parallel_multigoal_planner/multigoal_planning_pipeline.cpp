#include <algorithm>
#include <chrono>
#include <limits>
#include <sstream>
#include <stdexcept>

#include <parallel_multigoal_planner/multigoal_planning_pipeline.hpp>
#include <parallel_multigoal_planner/joint_order_utils.hpp>
#include <parallel_multigoal_planner/graph_core_ros.hpp>

#include <graph_core/graph/node.h>
#include <graph_core/metrics/euclidean_metrics.h>
#include <graph_core/samplers/uniform_sampler.h>
#include <moveit_collision_checker/collision_checkers/parallel_moveit_collision_checker.h>

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <rclcpp/version.h>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

namespace parallel_multigoal_planner
{

namespace
{
// Humble's create_client() only takes rmw_qos_profile_t; Jazzy (rclcpp 28+) takes rclcpp::QoS
// and deprecates the rmw overload.
#if RCLCPP_VERSION_MAJOR >= 28
rclcpp::QoS serviceQoS() {return rclcpp::ServicesQoS();}
#else
const rmw_qos_profile_t & serviceQoS() {return rmw_qos_profile_services_default;}
#endif
}  // namespace

MultigoalPlanningPipeline::MultigoalPlanningPipeline(const rclcpp::Node::SharedPtr& node,
                                                     const graph::core::LoggerPtr& logger)
  : node_(node), logger_(logger)
{
  const std::string ik_solver_ns = node_->declare_parameter<std::string>("ik_solver_ns", "ik_solver");
  const std::string planning_scene_service =
      node_->declare_parameter<std::string>("planning_scene_service", "/get_planning_scene");

  service_timeout_s_ = node_->declare_parameter<double>("service_timeout_s", 5.0);
  default_allowed_planning_time_ = node_->declare_parameter<double>("default_allowed_planning_time", 5.0);
  direct_connect_time_ = node_->declare_parameter<double>("direct_connect_time", 0.2);
  max_iterations_ = static_cast<unsigned int>(node_->declare_parameter<int>("max_iterations", 1000000));
  feedback_period_iterations_ =
      static_cast<unsigned int>(std::max<int64_t>(1, node_->declare_parameter<int>("feedback_period_iterations", 200)));
  waypoint_dt_s_ = node_->declare_parameter<double>("waypoint_dt_s", 0.5);
  checker_resolution_ = node_->declare_parameter<double>("checker_resolution", 0.02);
  checker_threads_ = static_cast<int>(node_->declare_parameter<int>("checker_threads", 4));
  // Read at every request: refinement time allowed after the first solution (< 0: until allowed_planning_time).
  node_->declare_parameter<double>("max_refine_time", -1.0);
  // Read at every request: [m] added to the padding of the links moved by the group (robot-world checks only).
  node_->declare_parameter<double>("collision_padding", 0.0);

  RCLCPP_DEBUG(node_->get_logger(),
               "Parameters: service_timeout_s=%.3f default_allowed_planning_time=%.3f direct_connect_time=%.3f "
               "max_iterations=%u feedback_period_iterations=%u waypoint_dt_s=%.3f checker_resolution=%.4f checker_threads=%d "
               "(mirrt* parameters under '%s.')",
               service_timeout_s_, default_allowed_planning_time_, direct_connect_time_, max_iterations_,
               feedback_period_iterations_, waypoint_dt_s_, checker_resolution_, checker_threads_, kMirrtStarPrefix);

  // Kinematics plugins are not needed: IK comes from the ik_solver node.
  robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(node_, "robot_description", false);
  robot_model_ = robot_model_loader_->getModel();
  if (!robot_model_)
    throw std::runtime_error("MultigoalPlanningPipeline: unable to load the robot model from robot_description");

  cb_group_bounds_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cb_group_ik_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cb_group_scene_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  bounds_client_ = node_->create_client<ik_solver_msgs::srv::GetBound>(
      "/" + ik_solver_ns + "/get_bounds", serviceQoS(), cb_group_bounds_);
  ik_client_ = node_->create_client<ik_solver_msgs::srv::GetIkArray>(
      "/" + ik_solver_ns + "/get_task_redundant_ik_array", serviceQoS(), cb_group_ik_);
  scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>(planning_scene_service, serviceQoS(),
                                                                           cb_group_scene_);

  RCLCPP_DEBUG(node_->get_logger(), "Service clients created: '%s', '%s', '%s'", bounds_client_->get_service_name(),
               ik_client_->get_service_name(), scene_client_->get_service_name());

  goal_builder_ = std::make_unique<GoalSetBuilder>(bounds_client_, ik_client_, logger_, service_timeout_s_);
}

bool MultigoalPlanningPipeline::ensureIkBounds(std::string& error) const
{
  std::lock_guard<std::mutex> lk(ik_bounds_mtx_);
  if (ik_bounds_ready_)
    return true;

  RCLCPP_DEBUG(node_->get_logger(), "Fetching joint bounds from get_bounds service...");
  Eigen::VectorXd lb, ub;
  if (!goal_builder_->fetchJointModel(ik_joint_names_, lb, ub, error))
    return false;

  ik_lower_bound_.assign(lb.data(), lb.data() + lb.size());
  ik_upper_bound_.assign(ub.data(), ub.data() + ub.size());
  for (size_t i = 0; i < ik_joint_names_.size(); ++i)
    RCLCPP_DEBUG(node_->get_logger(), "  joint[%zu] '%s' bounds=[%.4f, %.4f]", i, ik_joint_names_[i].c_str(),
                 ik_lower_bound_[i], ik_upper_bound_[i]);

  ik_bounds_ready_ = true;
  return true;
}

bool MultigoalPlanningPipeline::resolveGroup(const std::string& group_name, std::vector<std::string>& joint_names,
                                             Eigen::VectorXd& lower_bound, Eigen::VectorXd& upper_bound,
                                             std::string& error) const
{
  const moveit::core::JointModelGroup* jmg = robot_model_->getJointModelGroup(group_name);
  if (!jmg)
  {
    error = "planning group '" + group_name + "' not found in the robot model";
    return false;
  }
  // Same joint order used by MoveitCollisionChecker.
  joint_names = jmg->getActiveJointModelNames();

  if (!ensureIkBounds(error))
    return false;

  std::lock_guard<std::mutex> lk(ik_bounds_mtx_);
  std::string reorder_err;
  if (!reorderByJointName(ik_joint_names_, ik_lower_bound_, joint_names, lower_bound, reorder_err) ||
      !reorderByJointName(ik_joint_names_, ik_upper_bound_, joint_names, upper_bound, reorder_err))
  {
    error = "ik_solver bounds do not match group '" + group_name + "': " + reorder_err;
    return false;
  }
  return true;
}

bool MultigoalPlanningPipeline::fetchPlanningScene(planning_scene::PlanningScenePtr& scene, std::string& error) const
{
  if (!scene_client_->wait_for_service(std::chrono::duration<double>(service_timeout_s_)))
  {
    error = std::string("planning scene service '") + scene_client_->get_service_name() + "' not available";
    return false;
  }
  auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  using C = moveit_msgs::msg::PlanningSceneComponents;
  req->components.components = C::SCENE_SETTINGS | C::ROBOT_STATE | C::ROBOT_STATE_ATTACHED_OBJECTS |
                               C::WORLD_OBJECT_NAMES | C::WORLD_OBJECT_GEOMETRY | C::OCTOMAP | C::TRANSFORMS |
                               C::ALLOWED_COLLISION_MATRIX | C::LINK_PADDING_AND_SCALING | C::OBJECT_COLORS;
  auto future = scene_client_->async_send_request(req);
  if (future.wait_for(std::chrono::duration<double>(service_timeout_s_)) != std::future_status::ready)
  {
    error = "timeout waiting for the planning scene";
    return false;
  }
  scene = std::make_shared<planning_scene::PlanningScene>(robot_model_);
  if (!scene->setPlanningSceneMsg(future.get()->scene))
  {
    error = "unable to apply the planning scene";
    return false;
  }
  return true;
}

Eigen::VectorXd MultigoalPlanningPipeline::vectorFromJointState(const sensor_msgs::msg::JointState& js,
                                                                const std::vector<std::string>& joint_order, bool& ok,
                                                                std::string& error)
{
  Eigen::VectorXd out;
  ok = reorderByJointName(js.name, js.position, joint_order, out, error);
  return out;
}

PlanningResult MultigoalPlanningPipeline::plan(const moveit_msgs::msg::MotionPlanRequest& req, bool verbose,
                                               const FeedbackFcn& feedback, const CancelFcn& is_canceling,
                                               const PlanningHooks& hooks) const
{
  PlanningResult result;

  auto publish_feedback = [&](const std::string& status, float progress)
  {
    RCLCPP_DEBUG(node_->get_logger(), "plan: feedback '%s' (%.2f)", status.c_str(), progress);
    if (feedback)
      feedback(status, progress);
  };
  auto fail = [&](int32_t error_code)
  {
    result.response = errorResponse(req, error_code);
    return result;
  };

  publish_feedback("Resolving joint model", 0.02f);

  PlanningContext ctx;
  ctx.request = &req;
  ctx.verbose = verbose;
  ctx.logger = logger_;

  std::string err;
  if (!resolveGroup(req.group_name, ctx.joint_names, ctx.lower_bound, ctx.upper_bound, err))
  {
    RCLCPP_ERROR(node_->get_logger(), "Cannot resolve joint model: %s", err.c_str());
    return fail(moveit_msgs::msg::MoveItErrorCodes::INVALID_GROUP_NAME);
  }

  publish_feedback("Fetching planning scene", 0.05f);

  if (!fetchPlanningScene(ctx.scene, err))
  {
    RCLCPP_ERROR(node_->get_logger(), "Cannot get the planning scene: %s", err.c_str());
    return fail(moveit_msgs::msg::MoveItErrorCodes::FAILURE);
  }

  // Safety margin: edges are checked at discrete points, so a path that grazes an obstacle may touch it between
  // two checks. The padding grows the links moved by the group; start and goals are checked with it too.
  const double padding = std::max(0.0, node_->get_parameter("collision_padding").as_double());
  if (const auto* jmg = robot_model_->getJointModelGroup(req.group_name); padding > 0.0 && jmg)
  {
    auto& env = ctx.scene->getCollisionEnvNonConst();
    for (const moveit::core::LinkModel* link : jmg->getUpdatedLinkModelsWithGeometry())
      env->setLinkPadding(link->getName(), env->getLinkPadding(link->getName()) + padding);
  }

  // One checker per request, on a snapshot of the scene taken now: requests running in parallel do not share state.
  auto moveit_checker = std::make_shared<graph::collision_check::ParallelMoveitCollisionChecker>(
      ctx.scene, req.group_name, logger_, checker_threads_, checker_resolution_);
  moveit_checker->setVerbose(verbose);
  RCLCPP_DEBUG(node_->get_logger(), "plan: collision checker created for group '%s' (%zu joints).",
               req.group_name.c_str(), ctx.joint_names.size());

  bool ok = false;
  ctx.start_q = vectorFromJointState(req.start_state.joint_state, ctx.joint_names, ok, err);
  if (!ok)
  {
    RCLCPP_ERROR(node_->get_logger(), "Invalid start_state: %s", err.c_str());
    return fail(moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE);
  }

  {
    std::stringstream ss;
    ss << ctx.start_q.transpose();
    RCLCPP_DEBUG(node_->get_logger(), "plan: start_q = [%s]", ss.str().c_str());
  }

  ctx.allowed_time = (req.allowed_planning_time > 0.0) ? req.allowed_planning_time : default_allowed_planning_time_;

  // addStart() does not check the start: without this the solver would plan for the whole time budget.
  if (!moveit_checker->check(ctx.start_q))
  {
    RCLCPP_ERROR(node_->get_logger(), "Start state in collision%s.",
                 padding > 0.0 ? (" (collision_padding " + std::to_string(padding) + " m included)").c_str() : "");
    return fail(moveit_msgs::msg::MoveItErrorCodes::START_STATE_IN_COLLISION);
  }

  if (hooks.on_start)
  {
    int32_t error_code = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    if (!hooks.on_start(ctx, error_code, err))
    {
      RCLCPP_ERROR(node_->get_logger(), "Request rejected: %s", err.c_str());
      return fail(error_code);
    }
  }

  graph::core::CollisionCheckerPtr checker = moveit_checker;
  if (hooks.make_checker)
    checker = hooks.make_checker(ctx, moveit_checker);

  publish_feedback("Building candidate goal set", 0.10f);

  std::vector<Eigen::VectorXd> goal_configs;
  if (!goal_builder_->buildGoalConfigurations(req.goal_constraints, ctx.joint_names, checker, goal_configs, err))
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to build goal set: %s", err.c_str());
    return fail(moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS);
  }
  result.candidate_goals = goal_configs.size();

  if (goal_configs.empty())
  {
    RCLCPP_ERROR(node_->get_logger(), "No candidate goal configuration survived IK/collision filtering.");
    return fail(moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION);
  }

  if (verbose)
    RCLCPP_INFO(node_->get_logger(), "Registered %zu candidate goal configuration(s) from %zu goal_constraints element(s).",
                goal_configs.size(), req.goal_constraints.size());

  RCLCPP_DEBUG(node_->get_logger(), "plan: %zu candidate goal configuration(s) built.", goal_configs.size());

  publish_feedback("Planning", 0.30f);

  auto metrics = std::make_shared<graph::core::EuclideanMetrics>(logger_);
  graph::core::SamplerPtr sampler =
      hooks.make_sampler ? hooks.make_sampler(ctx) :
                           std::make_shared<graph::core::UniformSampler>(ctx.lower_bound, ctx.upper_bound, logger_);
  auto goal_cost_fcn = std::make_shared<graph::core::GoalCostFunctionBase>();

  std::shared_ptr<graph::mirrt_star::MultigoalSolver> solver =
      hooks.make_solver ?
          hooks.make_solver(ctx, metrics, checker, sampler, goal_cost_fcn) :
          std::make_shared<graph::mirrt_star::MultigoalSolver>(metrics, checker, sampler, goal_cost_fcn, logger_);
  // Read the mirrt* parameters at every request, so changes made with `ros2 param set` are used
  const graph::core::ParamMap mirrt_params = graphParamsFromNode(node_, kMirrtStarPrefix);
  RCLCPP_DEBUG(node_->get_logger(), "plan: configuring MultigoalSolver with %zu parameter(s) under '%s.' (allowed_time=%.3f s).",
               mirrt_params.size(), kMirrtStarPrefix, ctx.allowed_time);
  solver->config(mirrt_params);

  auto start_node = std::make_shared<graph::core::Node>(ctx.start_q, logger_);
  if (!solver->addStart(start_node))
  {
    RCLCPP_ERROR(node_->get_logger(), "MultigoalSolver::addStart() failed (start state in collision?).");
    return fail(moveit_msgs::msg::MoveItErrorCodes::START_STATE_IN_COLLISION);
  }

  double utopia = std::numeric_limits<double>::infinity();  // min ||goal - start|| over the registered goals
  for (const auto& q : goal_configs)
  {
    auto goal_node = std::make_shared<graph::core::Node>(q, logger_);
    if (solver->addGoal(goal_node, direct_connect_time_, 0.0))
    {
      ++result.registered_goals;
      utopia = std::min(utopia, (q - ctx.start_q).norm());
    }
    else
    {
      std::stringstream ss;
      ss << q.transpose();
      RCLCPP_DEBUG(node_->get_logger(), "plan: addGoal() rejected candidate [%s]", ss.str().c_str());
    }
  }
  result.utopia = utopia;
  RCLCPP_DEBUG(node_->get_logger(), "plan: %u/%zu goal(s) registered with the solver.", result.registered_goals,
               goal_configs.size());

  if (result.registered_goals == 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "None of the %zu candidate goals could be registered with the solver.",
                 goal_configs.size());
    return fail(moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS);
  }

  solver->finalizeProblem();

  // Stopping criterion: the cost is within the utopia threshold (same rule as mirrt*: cost <= (1 + tol) * utopia),
  // the time budget is over, or max_refine_time seconds passed since the first solution
  // (< 0: no limit, refine until allowed_time; 0: return the first solution).
  // Read at every request, so `ros2 param set` changes are used.
  const double max_refine_time = node_->get_parameter("max_refine_time").as_double();
  const double utopia_tolerance =
      node_->get_parameter_or<double>(std::string(kMirrtStarPrefix) + ".utopia_tolerance", 0.01);
  const double cost_threshold = (1.0 + std::max(0.0, utopia_tolerance)) * utopia;
  auto converged = [&]() { return solver->solved() && solver->getCost() <= cost_threshold; };

  // finalizeProblem()/addGoal() may already have found a direct connection
  bool solved = solver->solved();
  RCLCPP_DEBUG(node_->get_logger(),
               "plan: problem finalized, solved before loop=%d, utopia=%.4f, threshold=%.4f, max_refine_time=%.3f. "
               "Entering planning loop.",
               static_cast<int>(solved), utopia, cost_threshold, max_refine_time);

  const auto tic = std::chrono::steady_clock::now();
  result.first_solution_time = solved ? 0.0 : -1.0;
  result.stop_reason = "max_iterations";
  double total_iteration_time = 0.0;
  graph::core::PathPtr solution;
  unsigned int iter = 0;
  for (; iter < max_iterations_; ++iter)
  {
    if (is_canceling && is_canceling())
    {
      RCLCPP_DEBUG(node_->get_logger(), "plan: request canceled at iteration %u.", iter);
      result.canceled = true;
      result.iterations = iter;
      return fail(moveit_msgs::msg::MoveItErrorCodes::PREEMPTED);
    }

    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - tic).count();
    if (converged())
    {
      result.stop_reason = "utopia threshold reached";
      break;
    }
    if (elapsed >= ctx.allowed_time)
    {
      result.stop_reason = "time budget exhausted";
      break;
    }
    if (solved && max_refine_time >= 0.0 && elapsed - result.first_solution_time >= max_refine_time)
    {
      result.stop_reason = "max_refine_time reached";
      break;
    }

    // update() returns true at every improvement of the global best cost, not only at convergence.
    const auto iter_tic = std::chrono::steady_clock::now();
    const bool improved = solver->update(solution);
    const double iter_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - iter_tic).count();
    total_iteration_time += iter_time;
    result.max_iteration_time = std::max(result.max_iteration_time, iter_time);
    result.min_iteration_time = (iter == 0) ? iter_time : std::min(result.min_iteration_time, iter_time);

    if (improved)
    {
      ++result.improvements;
      if (!solved)
      {
        solved = true;
        result.first_solution_time = elapsed;
        RCLCPP_DEBUG(node_->get_logger(), "plan: first solution at iteration %u (%.3f s), cost %.4f.", iter,
                     elapsed, solver->getCost());
      }
    }
    solved = solved || solver->solved();

    if (iter % feedback_period_iterations_ == 0)
      publish_feedback("Planning (iteration " + std::to_string(iter) +
                           (solved ? ", cost " + std::to_string(solver->getCost()) : std::string()) + ")",
                       0.30f + 0.60f * static_cast<float>(std::min(1.0, elapsed / ctx.allowed_time)));
  }

  result.iterations = iter;
  result.average_iteration_time = iter > 0 ? total_iteration_time / iter : 0.0;
  result.planning_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - tic).count();

  // The best solution is kept by the solver: `solution` from update() may be stale or unset (e.g. when a goal
  // was directly connected inside addGoal(), before the loop).
  if (solved)
    solution = solver->getSolution();

  RCLCPP_DEBUG(node_->get_logger(),
               "plan: planning loop ended after %u iteration(s), %.3f s (%s), solved=%d, %u improvement(s), "
               "first solution at %.3f s.",
               iter, result.planning_time, result.stop_reason.c_str(), static_cast<int>(solved), result.improvements,
               result.first_solution_time);
  if (verbose && solved && solution)
    RCLCPP_INFO(node_->get_logger(), "Solved in %.3f s (%s): cost %.4f, utopia %.4f (ratio %.4f), first solution at %.3f s.",
                result.planning_time, result.stop_reason.c_str(), solution->cost(), utopia, solution->cost() / utopia,
                result.first_solution_time);

  if (!solved || !solution)
  {
    RCLCPP_ERROR(node_->get_logger(), "No solution found within %.2f s (%u iterations).", ctx.allowed_time, iter);
    return fail(moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED);
  }

  if (hooks.post_process)
  {
    publish_feedback("Post-processing solution", 0.92f);
    if (graph::core::PathPtr processed = hooks.post_process(ctx, checker, metrics, solution))
      solution = processed;
  }

  RCLCPP_DEBUG(node_->get_logger(), "plan: solution cost=%.4f, %zu waypoint(s).", solution->cost(),
               solution->getWaypoints().size());

  publish_feedback("Converting solution", 0.95f);

  result.solution = solution;
  result.response = pathToMotionPlanResponse(req, ctx.joint_names, ctx.start_q, solution, result.planning_time);
  return result;
}

moveit_msgs::msg::MotionPlanResponse
MultigoalPlanningPipeline::pathToMotionPlanResponse(const moveit_msgs::msg::MotionPlanRequest& req,
                                                    const std::vector<std::string>& joint_names,
                                                    const Eigen::VectorXd& start_q,
                                                    const graph::core::PathPtr& solution, double planning_time) const
{
  moveit_msgs::msg::MotionPlanResponse out;
  out.trajectory_start = req.start_state;
  out.group_name = req.group_name;
  out.planning_time = planning_time;

  std::vector<Eigen::VectorXd> waypoints;
  waypoints.push_back(start_q);
  for (const auto& wp : solution->getWaypoints())
    waypoints.push_back(wp);

  trajectory_msgs::msg::JointTrajectory jt;
  jt.joint_names = joint_names;
  jt.points.reserve(waypoints.size());

  rclcpp::Duration time_from_start = rclcpp::Duration::from_seconds(0.0);
  for (const auto& wp : waypoints)
  {
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions.resize(static_cast<size_t>(wp.size()));
    for (Eigen::Index i = 0; i < wp.size(); ++i)
      pt.positions[static_cast<size_t>(i)] = wp(i);

    const int64_t ns = time_from_start.nanoseconds();
    pt.time_from_start.sec = static_cast<int32_t>(ns / 1000000000LL);
    pt.time_from_start.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    jt.points.push_back(std::move(pt));

    time_from_start = time_from_start + rclcpp::Duration::from_seconds(waypoint_dt_s_);
  }

  RCLCPP_DEBUG(node_->get_logger(), "pathToMotionPlanResponse: %zu trajectory point(s), dt=%.3f s.", jt.points.size(),
               waypoint_dt_s_);
  out.trajectory.joint_trajectory = std::move(jt);
  out.error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  return out;
}

moveit_msgs::msg::MotionPlanResponse
MultigoalPlanningPipeline::errorResponse(const moveit_msgs::msg::MotionPlanRequest& req, int32_t error_code)
{
  RCLCPP_DEBUG(rclcpp::get_logger("parallel_multigoal_planner"), "errorResponse: error_code=%d", error_code);
  moveit_msgs::msg::MotionPlanResponse out;
  out.trajectory_start = req.start_state;
  out.group_name = req.group_name;
  out.planning_time = 0.0;
  out.error_code.val = error_code;
  return out;
}

}  // namespace parallel_multigoal_planner
