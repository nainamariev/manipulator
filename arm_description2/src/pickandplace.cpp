#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <moveit/move_group_interface/move_group_interface.h>
#include "interfaces/action/pick_and_place.hpp"
#include <chrono>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using PickPlace = interfaces::action::PickAndPlace;
using PickPlaceGoalHandle = rclcpp_action::ServerGoalHandle<PickPlace>;
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using FJT = control_msgs::action::FollowJointTrajectory;
using namespace std::placeholders;

class PickPlaceServerNode : public rclcpp::Node
{
public:
    explicit PickPlaceServerNode(const rclcpp::NodeOptions &options)
    : Node("pick_and_place_server", options)
    {
        cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        pick_and_place_server_ = rclcpp_action::create_server<PickPlace>(
            this,
            "pick_place",
            std::bind(&PickPlaceServerNode::goal_callback, this, _1, _2),
            std::bind(&PickPlaceServerNode::cancel_callback, this, _1),
            std::bind(&PickPlaceServerNode::handle_accepted_callback, this, _1),
            rcl_action_server_get_default_options(),
            cb_group_);
        RCLCPP_INFO(this->get_logger(), "Action server has been started");

        // Gripper settings (override from the launch file)
        auto declare = [this](const std::string &name, const auto &value) {
            if (!this->has_parameter(name)) {
                this->declare_parameter(name, value);
            }
        };
        declare("use_gripper", true);
        declare("gripper_joint", std::string("Revolute6"));
        declare("gripper_action", std::string("/gripper_controller/follow_joint_trajectory"));
        declare("gripper_open", 0.8);
        declare("gripper_close", 0.0);

        use_gripper_ = this->get_parameter("use_gripper").as_bool();
        gripper_joint_ = this->get_parameter("gripper_joint").as_string();
        gripper_open_ = this->get_parameter("gripper_open").as_double();
        gripper_close_ = this->get_parameter("gripper_close").as_double();
        gripper_client_ = rclcpp_action::create_client<FJT>(
            this, this->get_parameter("gripper_action").as_string());

        if (use_gripper_ && gripper_open_ == gripper_close_) {
            RCLCPP_WARN(this->get_logger(),
                "gripper_open == gripper_close (%.3f): the gripper will not visibly move. "
                "Set both parameters.", gripper_open_);
        }
    }

private:
    rclcpp_action::GoalResponse goal_callback(
        const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const PickPlace::Goal> goal)
    {
        (void)uuid;
        RCLCPP_INFO(this->get_logger(), "Received a new goal");

        // Validate new goal
        if (goal->planning_group.empty()) {
            RCLCPP_WARN(this->get_logger(), "planning_group is empty, reject goal");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (goal->target_type != "pose" && goal->target_type != "joint") {
            RCLCPP_WARN(this->get_logger(), "target_type must be 'pose' or 'joint', reject goal");
            return rclcpp_action::GoalResponse::REJECT;
        }

        // New goal is valid: preempt the previous goal and stop its motion
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (goal_handle_ && goal_handle_->is_active()) {
                preempted_goal_id_ = goal_handle_->get_goal_id();
                has_preempted_ = true;
                if (active_mg_) {
                    active_mg_->stop();
                }
            }
        }

        RCLCPP_INFO(this->get_logger(), "Accept goal");
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse cancel_callback(
        const std::shared_ptr<PickPlaceGoalHandle> goal_handle)
    {
        (void)goal_handle;
        RCLCPP_INFO(this->get_logger(), "Received cancel request");
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_mg_) {
            active_mg_->stop();
        }
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted_callback(
        const std::shared_ptr<PickPlaceGoalHandle> goal_handle)
    {
        // Run in a separate thread so the executor is free to keep serving callbacks
        std::thread{std::bind(&PickPlaceServerNode::execute_goal, this, goal_handle)}.detach();
    }

    bool is_preempted(const std::shared_ptr<PickPlaceGoalHandle> &goal_handle)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return has_preempted_ && goal_handle->get_goal_id() == preempted_goal_id_;
    }

    // Plan and execute one target. Returns true on success, else fills err.
    bool move_to(
        MoveGroup &mg, const std::string &target_type,
        const geometry_msgs::msg::Pose &pose, const std::vector<double> &joints,
        std::string &err)
    {
        mg.setStartStateToCurrentState();
        mg.clearPoseTargets();

        if (target_type == "pose") {
            mg.setPoseTarget(pose);
        } else {
            if (joints.size() != mg.getActiveJoints().size()) {
                err = "Expected " + std::to_string(mg.getActiveJoints().size()) +
                      " joint values, got " + std::to_string(joints.size());
                return false;
            }
            if (!mg.setJointValueTarget(joints)) {
                err = "Joint target is out of limits";
                return false;
            }
        }

        MoveGroup::Plan plan;
        if (mg.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
            err = "Planning failed";
            return false;
        }
        if (mg.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
            err = "Execution failed or was stopped";
            return false;
        }
        return true;
    }

    // Send one position to the gripper controller and wait for it to finish
    bool move_gripper(double position, std::string &err)
    {
        using namespace std::chrono_literals;
        if (!gripper_client_->wait_for_action_server(2s)) {
            err = "Gripper action server not available";
            return false;
        }

        FJT::Goal goal;
        goal.trajectory.joint_names = {gripper_joint_};
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = {position};
        point.time_from_start = rclcpp::Duration::from_seconds(1.0);
        goal.trajectory.points.push_back(point);

        auto send_future = gripper_client_->async_send_goal(goal);
        if (send_future.wait_for(5s) != std::future_status::ready) {
            err = "Timed out sending gripper goal";
            return false;
        }
        auto gh = send_future.get();
        if (!gh) {
            err = "Gripper goal was rejected (check gripper_joint name)";
            return false;
        }

        auto result_future = gripper_client_->async_get_result(gh);
        if (result_future.wait_for(10s) != std::future_status::ready) {
            err = "Timed out waiting for gripper result";
            return false;
        }
        auto res = result_future.get();
        if (res.code != rclcpp_action::ResultCode::SUCCEEDED) {
            err = "Gripper motion did not succeed (code " +
                  std::to_string(static_cast<int>(res.code)) + ")";
            return false;
        }
        return true;
    }

    void execute_goal(const std::shared_ptr<PickPlaceGoalHandle> goal_handle)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            this->goal_handle_ = goal_handle;
            has_preempted_ = false;   // fresh goal, clear any old preempt flag
        }

        const auto goal = goal_handle->get_goal();
        auto result = std::make_shared<PickPlace::Result>();
        auto feedback = std::make_shared<PickPlace::Feedback>();

        // Ends the goal with the right terminal state
        auto finish = [&](bool ok, const std::string &msg) {
            result->success = ok;
            result->message = msg;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                active_mg_.reset();
            }
            if (is_preempted(goal_handle)) {
                result->message = "Preempted by another goal";
                goal_handle->abort(result);
            } else if (goal_handle->is_canceling()) {
                goal_handle->canceled(result);
            } else if (ok) {
                goal_handle->succeed(result);
            } else {
                goal_handle->abort(result);
            }
        };

        RCLCPP_INFO(this->get_logger(), "Execute goal");

        std::shared_ptr<MoveGroup> mg;
        try {
            mg = std::make_shared<MoveGroup>(shared_from_this(), goal->planning_group);
        } catch (const std::exception &e) {
            finish(false, std::string("Could not create MoveGroup: ") + e.what());
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            active_mg_ = mg;
        }

        mg->setPlanningTime(10.0);
        mg->setMaxVelocityScalingFactor(0.3);
        mg->setMaxAccelerationScalingFactor(0.3);
        mg->setGoalPositionTolerance(0.005);       // 5 mm
        mg->setGoalOrientationTolerance(0.1);
        if (!goal->reference_frame.empty()) {
            mg->setPoseReferenceFrame(goal->reference_frame);
        }
        if (!goal->end_effector_link.empty()) {
            mg->setEndEffectorLink(goal->end_effector_link);
        }

        std::string err;

        auto gripper_step = [&](const std::string &stage, double position) -> bool {
            if (!use_gripper_) {
                return true;
            }
            feedback->stage = stage;
            goal_handle->publish_feedback(feedback);
            return move_gripper(position, err);
        };

        // ---- OPEN GRIPPER ----
        if (!gripper_step("opening_gripper", gripper_open_)) {
            finish(false, "Gripper open failed: " + err);
            return;
        }

        // ---- PICK ----
        feedback->stage = "moving_to_pick";
        goal_handle->publish_feedback(feedback);
        if (!move_to(*mg, goal->target_type, goal->pick_pose, goal->pick_joints, err)) {
            finish(false, "Pick failed: " + err);
            return;
        }
        if (is_preempted(goal_handle) || goal_handle->is_canceling()) {
            finish(false, "Stopped after pick");
            return;
        }

        // ---- CLOSE GRIPPER (grasp) ----
        if (!gripper_step("closing_gripper", gripper_close_)) {
            finish(false, "Gripper close failed: " + err);
            return;
        }

        // ---- PLACE ----
        feedback->stage = "moving_to_place";
        goal_handle->publish_feedback(feedback);
        if (!move_to(*mg, goal->target_type, goal->place_pose, goal->place_joints, err)) {
            finish(false, "Place failed: " + err);
            return;
        }

        // ---- OPEN GRIPPER (release) ----
        if (!gripper_step("releasing_gripper", gripper_open_)) {
            finish(false, "Gripper release failed: " + err);
            return;
        }

        feedback->stage = "done";
        goal_handle->publish_feedback(feedback);
        finish(true, "Reached pick and place targets");
    }

    rclcpp_action::Server<PickPlace>::SharedPtr pick_and_place_server_;
    rclcpp::CallbackGroup::SharedPtr cb_group_;
    std::mutex mutex_;
    std::shared_ptr<PickPlaceGoalHandle> goal_handle_;
    rclcpp_action::GoalUUID preempted_goal_id_;
    bool has_preempted_ = false;
    std::shared_ptr<MoveGroup> active_mg_;

    rclcpp_action::Client<FJT>::SharedPtr gripper_client_;
    bool use_gripper_ = true;
    std::string gripper_joint_;
    double gripper_open_ = 0.0;
    double gripper_close_ = 0.0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    // MoveIt parameters (robot_description, SRDF, kinematics) come from the launch file
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<PickPlaceServerNode>(options);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}