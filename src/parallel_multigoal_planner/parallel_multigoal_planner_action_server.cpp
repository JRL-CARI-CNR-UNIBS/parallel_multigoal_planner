#include <thread>

#include <parallel_multigoal_planner/parallel_multigoal_planner_action_server.hpp>
#include <parallel_multigoal_planner/graph_core_ros.hpp>

#include <moveit_msgs/msg/move_it_error_codes.hpp>

namespace parallel_multigoal_planner
{

ParallelMultigoalPlannerActionServer::ParallelMultigoalPlannerActionServer(const rclcpp::Node::SharedPtr& node)
  : node_(node)
{
  // graph_core / mirrt* messages go to the child logger "<node>.graph_core", so their level can be set
  // separately, e.g. --ros-args --log-level parallel_multigoal_planner.graph_core:=debug
  graph::core::LoggerPtr logger = std::make_shared<RclcppGraphLogger>(node_->get_logger().get_child("graph_core"));
  pipeline_ = std::make_unique<MultigoalPlanningPipeline>(node_, logger);

  using std::placeholders::_1;
  using std::placeholders::_2;

  server_ = rclcpp_action::create_server<Action>(node_, "parallel_multigoal_plan",
                                                 std::bind(&ParallelMultigoalPlannerActionServer::handle_goal, this, _1, _2),
                                                 std::bind(&ParallelMultigoalPlannerActionServer::handle_cancel, this, _1),
                                                 std::bind(&ParallelMultigoalPlannerActionServer::handle_accepted, this, _1));

  RCLCPP_INFO(node_->get_logger(), "parallel_multigoal_plan action server ready (ik_solver_ns='%s', planning_scene_service='%s').",
              node_->get_parameter("ik_solver_ns").as_string().c_str(),
              node_->get_parameter("planning_scene_service").as_string().c_str());
}

rclcpp_action::GoalResponse ParallelMultigoalPlannerActionServer::handle_goal(const rclcpp_action::GoalUUID& /*uuid*/,
                                                                              std::shared_ptr<const Action::Goal> goal)
{
  if (!goal)
  {
    RCLCPP_DEBUG(node_->get_logger(), "handle_goal: null goal, rejecting.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  RCLCPP_DEBUG(node_->get_logger(),
               "handle_goal: group='%s' goal_constraints=%zu allowed_planning_time=%.3f verbose=%d",
               goal->motion_plan_request.group_name.c_str(), goal->motion_plan_request.goal_constraints.size(),
               goal->motion_plan_request.allowed_planning_time, static_cast<int>(goal->verbose));

  if (goal->motion_plan_request.goal_constraints.empty())
  {
    RCLCPP_ERROR(node_->get_logger(), "Rejected: goal_constraints is empty");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->motion_plan_request.group_name.empty())
  {
    RCLCPP_ERROR(node_->get_logger(), "Rejected: motion_plan_request.group_name is empty");
    return rclcpp_action::GoalResponse::REJECT;
  }

  RCLCPP_DEBUG(node_->get_logger(), "handle_goal: accepted.");
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse
ParallelMultigoalPlannerActionServer::handle_cancel(const std::shared_ptr<GoalHandle> /*gh*/)
{
  RCLCPP_DEBUG(node_->get_logger(), "handle_cancel: cancel request accepted.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ParallelMultigoalPlannerActionServer::handle_accepted(const std::shared_ptr<GoalHandle> gh)
{
  RCLCPP_DEBUG(node_->get_logger(), "handle_accepted: spawning execution thread.");
  std::thread{ std::bind(&ParallelMultigoalPlannerActionServer::execute, this, gh) }.detach();
}

void ParallelMultigoalPlannerActionServer::execute(const std::shared_ptr<GoalHandle> gh)
{
  const auto goal = gh->get_goal();
  auto feedback = std::make_shared<Action::Feedback>();
  auto result = std::make_shared<Action::Result>();

  RCLCPP_DEBUG(node_->get_logger(), "execute: started.");

  const PlanningResult outcome = pipeline_->plan(
      goal->motion_plan_request, goal->verbose,
      [&](const std::string& status, float progress)
      {
        feedback->status = status;
        feedback->progress = progress;
        gh->publish_feedback(feedback);
      },
      [&]() { return gh->is_canceling(); });

  result->motion_plan_response = outcome.response;
  if (outcome.canceled)
  {
    gh->canceled(result);
    return;
  }
  if (outcome.response.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    gh->abort(result);
    return;
  }

  feedback->status = "Done";
  feedback->progress = 1.0f;
  gh->publish_feedback(feedback);
  gh->succeed(result);
  RCLCPP_DEBUG(node_->get_logger(), "execute: goal succeeded.");
}

}  // namespace parallel_multigoal_planner
