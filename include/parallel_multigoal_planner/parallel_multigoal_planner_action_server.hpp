#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <parallel_multigoal_planner_msgs/action/parallel_multigoal_plan.hpp>

#include <parallel_multigoal_planner/multigoal_planning_pipeline.hpp>

namespace parallel_multigoal_planner
{

/**
 * @brief Action server for parallel_multigoal_planner_msgs/action/ParallelMultigoalPlan.
 *
 * Each accepted goal is executed on its own detached thread (see handle_accepted()) by
 * MultigoalPlanningPipeline::plan(), which:
 *  1. Takes the joint set of motion_plan_request.group_name from the MoveIt
 *     robot model, and the joint bounds from ik_solver's get_bounds (cached
 *     after the first call).
 *  2. Fetches the current planning scene from move_group (@c get_planning_scene)
 *     and builds a local graph::collision_check::ParallelMoveitCollisionChecker
 *     on it: all collision checks are done in-process, no collision service.
 *  3. Turns every element of motion_plan_request.goal_constraints into zero
 *     or more candidate joint-space goal configurations, via GoalSetBuilder
 *     (IK service + local collision check for Cartesian elements, straight
 *     pass-through for joint-space elements).
 *  4. Feeds the candidate set to a fresh graph::mirrt_star::MultigoalSolver
 *     and drives its update() loop directly (rather than the blocking
 *     TreeSolver::solve()) so that goal cancellation and feedback publishing
 *     both work, and so that it keeps refining after the first solution until
 *     the utopia threshold, the time budget, or max_refine_time.
 *  5. Converts the resulting graph::core::Path into a MotionPlanResponse.
 */
class ParallelMultigoalPlannerActionServer
{
public:
  using Action = parallel_multigoal_planner_msgs::action::ParallelMultigoalPlan;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  /// Prefix of the node parameters passed to the mirrt* solver.
  static constexpr const char* kMirrtStarPrefix = MultigoalPlanningPipeline::kMirrtStarPrefix;

  /**
   * @brief Create the planning pipeline and start the action server.
   *
   * The parameters are those of MultigoalPlanningPipeline. See docs/05-tuning-and-parameters.md.
   * @param node Node used for parameters, clients and the action server. It must not be added to an
   * executor yet: the robot model is loaded in the constructor.
   * @throw std::runtime_error if the robot model cannot be loaded.
   */
  explicit ParallelMultigoalPlannerActionServer(const rclcpp::Node::SharedPtr& node);

private:
  /**
   * @brief Accept every goal that has a group name and at least one goal constraint.
   */
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID& uuid,
                                          std::shared_ptr<const Action::Goal> goal);
  /**
   * @brief Accept cancellation; it is checked at every planner iteration.
   */
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> gh);
  /**
   * @brief Run execute() in a detached thread.
   */
  void handle_accepted(const std::shared_ptr<GoalHandle> gh);

  /**
   * @brief Plan for one goal with the pipeline and report the result.
   */
  void execute(const std::shared_ptr<GoalHandle> gh);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::unique_ptr<MultigoalPlanningPipeline> pipeline_;
};

}  // namespace parallel_multigoal_planner
