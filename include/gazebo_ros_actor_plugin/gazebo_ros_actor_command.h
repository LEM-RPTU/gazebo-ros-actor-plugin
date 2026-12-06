#pragma once

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Profiler.hh>
#include <gz/math/Angle.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include <sdf/Element.hh>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/follow_path.hpp>

namespace gazebo_ros_actor_plugin {

/// Moves a Gazebo actor. The actor has its own ROS node (named after the actor, in the optional
/// SDF <ros_namespace>) and can always be commanded in two ways, the newest command wins:
///   ~/cmd_vel (geometry_msgs/Twist)                 walk with this linear x / angular z velocity
///   ~/follow_path (nav2_msgs/action/FollowPath)     walk through the waypoints of a path, given in
///                                                    the world frame (frame_id "" or "world")
/// A new goal aborts the running one, a cmd_vel message aborts the running goal, and canceling
/// the goal stops the actor. It publishes its pose on ~/pose (geometry_msgs/PoseStamped) in the
/// frame "world" (the Gazebo world), stamped with the simulation time. No tf is published: how
/// "world" relates to e.g. the robot's "map" is unknown (the robot can spawn anywhere).
class GazeboRosActorCommand :
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
 public:
   GazeboRosActorCommand();
   ~GazeboRosActorCommand() override;
   void Configure(const gz::sim::Entity &_entity,
                  const std::shared_ptr<const sdf::Element> &_sdf,
                  gz::sim::EntityComponentManager &_ecm,
                  gz::sim::EventManager &_eventMgr) override;
   void PreUpdate(const gz::sim::UpdateInfo &_info,
                  gz::sim::EntityComponentManager &_ecm) override;

 private:
   using FollowPath = nav2_msgs::action::FollowPath;
   using FollowPathGoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;
   /// How a follow_path goal ends.
   enum class GoalOutcome { kSucceeded, kAborted, kCanceled };

   void StartRosNode(const std::string &actorName, const std::string &rosNamespace);
   void VelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
   // follow_path action server callbacks (called from the ROS thread)
   rclcpp_action::GoalResponse HandleGoal(const rclcpp_action::GoalUUID &uuid,
                                          std::shared_ptr<const FollowPath::Goal> goal);
   rclcpp_action::CancelResponse HandleCancel(const std::shared_ptr<FollowPathGoalHandle> goalHandle);
   void HandleAccepted(const std::shared_ptr<FollowPathGoalHandle> goalHandle);
   /// Ends a goal. Must be called without holding mutex_ (the goal handle has locks of its own).
   void FinishGoal(const std::shared_ptr<FollowPathGoalHandle> &goalHandle, GoalOutcome outcome);

   /// True once per 1 / posePublishRate_ of simulation time: then pose and feedback are published.
   bool PublishIsDue(const std::chrono::steady_clock::duration &simTime);
   void PublishPose(const gz::math::Pose3d &trajectoryPose, const std::chrono::steady_clock::duration &simTime);
   /// Length of the rest of the path from currentPose (2D, in m). Needs mutex_.
   double RemainingPathLength(const gz::math::Pose3d &currentPose) const;
   /// Each returns the distance walked in this time step (drives the walking animation).
   double MoveAlongPath(const gz::math::Pose3d &currentPose, double dt, gz::math::Pose3d &newPose);
   double MoveWithVelocity(const gz::math::Pose3d &currentPose, double dt, gz::math::Pose3d &newPose);
   void ChooseNewTarget();

   // ROS interface; the node is spun in its own thread, Gazebo calls PreUpdate() from another one.
   rclcpp::Node::SharedPtr rosNode_;
   rclcpp::executors::SingleThreadedExecutor::SharedPtr rosExecutor_;
   std::thread rosSpinThread_;
   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velSub_;
   rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub_;
   rclcpp_action::Server<FollowPath>::SharedPtr followPathServer_;
   // follow_path goal that is being walked (nullptr: none), guarded by mutex_. Whoever clears it
   // under the lock also ends the goal, so every goal is ended exactly once.
   std::shared_ptr<FollowPathGoalHandle> activeGoal_;

   gz::sim::Entity actorEntity_;
   double animationFactor_;
   std::chrono::steady_clock::duration lastUpdate_;
   // Last velocity command: linear x [m/s], angular z [rad/s]. Kept until the next command.
   double commandedLinearVelocity_{0.0};
   double commandedAngularVelocity_{0.0};
   double linVelocity_;
   double angVelocity_;
   // Path being followed (empty: none), in the actor's trajectory frame: (x, y, yaw).
   gz::math::Vector3d targetPose_;
   std::vector<gz::math::Vector3d> targetPoses_;
   int idx_;
   double linTolerance_;
   double angTolerance_;
   double defaultRotation_;
   std::mutex mutex_;  // guards the commanded velocity, the path and activeGoal_
   bool publishPose_{true};
   double posePublishRate_{30.0};  // also the rate of the follow_path feedback
   gz::math::Pose3d poseOffset_;
   std::chrono::steady_clock::duration lastPublishTime_{0};
};

} // namespace gazebo_ros_actor_plugin

