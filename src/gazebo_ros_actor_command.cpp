#include <gazebo_ros_actor_plugin/gazebo_ros_actor_command.h>

using namespace gazebo_ros_actor_plugin;

GazeboRosActorCommand::GazeboRosActorCommand()
  : actorEntity_(gz::sim::kNullEntity),
    animationFactor_(2.0),
    lastUpdate_(std::chrono::steady_clock::duration::zero()),
    linVelocity_(1.0),
    angVelocity_(IGN_DTOR(10)),
    idx_(0),
    linTolerance_(0.1),
    angTolerance_(IGN_DTOR(5)),
    defaultRotation_(M_PI/2) {
}

GazeboRosActorCommand::~GazeboRosActorCommand() {
  if (this->rosExecutor_) {
    this->rosExecutor_->cancel();
  }
  if (this->rosSpinThread_.joinable()) {
    this->rosSpinThread_.join();
  }
  // No rclcpp::shutdown(): other actors in the same Gazebo process may still use ROS.
}

void GazeboRosActorCommand::StartRosNode(
    const std::string &actorName, const std::string &rosNamespace) {
  if (!rclcpp::ok()) {
    // Gazebo handles Ctrl+C itself, so do not install ROS signal handlers in its process.
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }
  // Topics are private ("~/..."), so they are /<ros_namespace>/<actor name>/cmd_vel etc.
  this->rosNode_ = std::make_shared<rclcpp::Node>(actorName, rosNamespace);

  this->velSub_ = this->rosNode_->create_subscription<geometry_msgs::msg::Twist>(
    "~/cmd_vel", 10,
    std::bind(&GazeboRosActorCommand::VelCallback, this, std::placeholders::_1));
  if (this->publishPose_) {
    this->posePub_ = this->rosNode_->create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);
  }
  this->followPathServer_ = rclcpp_action::create_server<FollowPath>(
    this->rosNode_, "~/follow_path",
    std::bind(&GazeboRosActorCommand::HandleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&GazeboRosActorCommand::HandleCancel, this, std::placeholders::_1),
    std::bind(&GazeboRosActorCommand::HandleAccepted, this, std::placeholders::_1));

  this->rosExecutor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  this->rosExecutor_->add_node(this->rosNode_);
  this->rosSpinThread_ = std::thread([this]() { this->rosExecutor_->spin(); });

  ignmsg << "Actor [" << actorName << "] listens on " << this->velSub_->get_topic_name()
         << ", offers the action " << this->rosNode_->get_fully_qualified_name() << "/follow_path"
         << (this->posePub_ ? " and publishes its pose on " + std::string(this->posePub_->get_topic_name()) : "")
         << std::endl;
}

void GazeboRosActorCommand::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/) {

  this->actorEntity_ = _entity;

  auto actorComp = _ecm.Component<gz::sim::components::Actor>(this->actorEntity_);
  if (!actorComp)
  {
    ignerr << "Entity [" << _entity << "] is not an actor." << std::endl;
    return;
  }

  if (_sdf->HasElement("follow_mode") || _sdf->HasElement("vel_topic") ||
      _sdf->HasElement("path_topic") || _sdf->HasElement("pose_topic")) {
    ignwarn << "Actor SDF elements <follow_mode>, <vel_topic>, <path_topic> and <pose_topic> are "
            << "obsolete and ignored: every actor listens on ~/cmd_vel, offers ~/follow_path and publishes ~/pose." << std::endl;
  }
  std::string rosNamespace;
  if (_sdf->HasElement("ros_namespace")) {
    rosNamespace = _sdf->Get<std::string>("ros_namespace");
  }
  if (_sdf->HasElement("linear_tolerance")) {
    this->linTolerance_ = _sdf->Get<double>("linear_tolerance");
  }
  if (_sdf->HasElement("linear_velocity")) {
    this->linVelocity_ = _sdf->Get<double>("linear_velocity");
  }
  if (_sdf->HasElement("angular_tolerance")) {
    this->angTolerance_ = _sdf->Get<double>("angular_tolerance");
  }
  if (_sdf->HasElement("angular_velocity")) {
    this->angVelocity_ = _sdf->Get<double>("angular_velocity");
  }
  if (_sdf->HasElement("animation_factor")) {
    this->animationFactor_ = _sdf->Get<double>("animation_factor");
  }
  if (_sdf->HasElement("default_rotation")) {
    this->defaultRotation_ = _sdf->Get<double>("default_rotation");
  }
  if (_sdf->HasElement("publish_pose")) {
    this->publishPose_ = _sdf->Get<bool>("publish_pose");
  }
  if (_sdf->HasElement("pose_publish_rate")) {
    this->posePublishRate_ = _sdf->Get<double>("pose_publish_rate");
  }

  double offset_x = 0.0;
  double offset_y = 0.0;
  double offset_z = 0.0;
  double offset_roll = 0.0;
  double offset_pitch = 0.0;
  double offset_yaw = 0.0;
  if (_sdf->HasElement("pose_offset_x")) {
    offset_x = _sdf->Get<double>("pose_offset_x");
  }
  if (_sdf->HasElement("pose_offset_y")) {
    offset_y = _sdf->Get<double>("pose_offset_y");
  }
  if (_sdf->HasElement("pose_offset_z")) {
    offset_z = _sdf->Get<double>("pose_offset_z");
  }
  if (_sdf->HasElement("pose_offset_roll")) {
    offset_roll = _sdf->Get<double>("pose_offset_roll");
  }
  if (_sdf->HasElement("pose_offset_pitch")) {
    offset_pitch = _sdf->Get<double>("pose_offset_pitch");
  }
  if (_sdf->HasElement("pose_offset_yaw")) {
    offset_yaw = _sdf->Get<double>("pose_offset_yaw");
  }
  this->poseOffset_ = gz::math::Pose3d(
    offset_x, offset_y, offset_z,
    offset_roll, offset_pitch, offset_yaw
  );

  std::string animationName;

  // If animation not provided, use first one from SDF
  if (!_sdf->HasElement("animation"))
  {
    if (actorComp->Data().AnimationCount() < 1)
    {
      ignerr << "Actor SDF doesn't have any animations." << std::endl;
      return;
    }

    animationName = actorComp->Data().AnimationByIndex(0)->Name();
  }
  else
  {
    animationName = _sdf->Get<std::string>("animation");
  }

  if (animationName.empty())
  {
    ignerr << "Can't find actor's animation name." << std::endl;
    return;
  }

  auto animationNameComp = _ecm.Component<gz::sim::components::AnimationName>(_entity);
  if (nullptr == animationNameComp)
  {
    _ecm.CreateComponent(_entity, gz::sim::components::AnimationName(animationName));
  }
  else
  {
    *animationNameComp = gz::sim::components::AnimationName(animationName);
  }
  // Mark as a one-time-change so that the change is propagated to the GUI
  _ecm.SetChanged(_entity,
    gz::sim::components::AnimationName::typeId, gz::sim::ComponentState::OneTimeChange);

  // Set custom animation time from this plugin
  auto animTimeComp = _ecm.Component<gz::sim::components::AnimationTime>(_entity);
  if (nullptr == animTimeComp)
  {
    _ecm.CreateComponent(_entity, gz::sim::components::AnimationTime());
  }

  gz::math::Pose3d initialPose;
  auto poseComp = _ecm.Component<gz::sim::components::Pose>(_entity);
  if (nullptr == poseComp)
  {
    _ecm.CreateComponent(_entity, gz::sim::components::Pose(
      gz::math::Pose3d::Zero));
  }
  else
  {
    initialPose = poseComp->Data();

    // We'll be setting the actor's X/Y pose with respect to the world. So we
    // zero the current values.
    auto newPose = initialPose;
    newPose.Pos().X(0);
    newPose.Pos().Y(0);
    *poseComp = gz::sim::components::Pose(newPose);
  }

  // Having a trajectory pose prevents the actor from moving with the
  // SDF script
  auto trajPoseComp = _ecm.Component<gz::sim::components::TrajectoryPose>(_entity);
  if (nullptr == trajPoseComp)
  {
    // Leave Z to the pose component, control only 2D with Trajectory
    initialPose.Pos().Z(0);
    _ecm.CreateComponent(_entity, gz::sim::components::TrajectoryPose(initialPose));
  }

  this->lastUpdate_ = std::chrono::steady_clock::duration::zero();

  auto nameComp = _ecm.Component<gz::sim::components::Name>(_entity);
  const std::string actorName = nameComp ? nameComp->Data() : "actor";
  try {
    this->StartRosNode(actorName, rosNamespace);
  } catch (const std::exception &e) {
    // e.g. an actor name that is not a valid ROS node name
    ignerr << "Actor [" << actorName << "]: cannot start its ROS node: " << e.what() << std::endl;
  }
}

void GazeboRosActorCommand::VelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  std::shared_ptr<FollowPathGoalHandle> interruptedGoal;
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->commandedLinearVelocity_ = msg->linear.x;
    this->commandedAngularVelocity_ = msg->angular.z;
    // Newest command wins: any velocity command (also a zero one) ends a path being followed.
    this->targetPoses_.clear();
    interruptedGoal = std::move(this->activeGoal_);
    this->activeGoal_ = nullptr;
  }
  if (interruptedGoal) {
    RCLCPP_INFO(this->rosNode_->get_logger(), "cmd_vel received: aborting the follow_path goal");
    this->FinishGoal(interruptedGoal, GoalOutcome::kAborted);
  }
}

rclcpp_action::GoalResponse GazeboRosActorCommand::HandleGoal(
    const rclcpp_action::GoalUUID &/*uuid*/, std::shared_ptr<const FollowPath::Goal> goal) {
  // The path must be in the frame of the published pose. Other frames would need tf, which a
  // simulated actor does not have.
  const std::string &frame = goal->path.header.frame_id;
  if (!frame.empty() && frame != "world") {
    RCLCPP_WARN(this->rosNode_->get_logger(),
      "Rejecting follow_path goal: path frame_id is '%s', expected '' or 'world'", frame.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->path.poses.empty()) {
    RCLCPP_WARN(this->rosNode_->get_logger(), "Rejecting follow_path goal: the path has no poses");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GazeboRosActorCommand::HandleCancel(
    const std::shared_ptr<FollowPathGoalHandle> /*goalHandle*/) {
  return rclcpp_action::CancelResponse::ACCEPT;  // PreUpdate() stops the actor and ends the goal
}

void GazeboRosActorCommand::HandleAccepted(const std::shared_ptr<FollowPathGoalHandle> goalHandle) {
  // Convert the path once from the world frame into the trajectory frame the actor moves in
  // (the trajectory pose is relative to the spawn pose, see PublishPose()).
  std::vector<gz::math::Vector3d> waypoints;
  for (const auto &stampedPose : goalHandle->get_goal()->path.poses) {
    const auto &p = stampedPose.pose;
    const gz::math::Pose3d worldPose(
      p.position.x, p.position.y, p.position.z,
      p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    const gz::math::Pose3d trajectoryPose = worldPose - this->poseOffset_;
    waypoints.emplace_back(trajectoryPose.Pos().X(), trajectoryPose.Pos().Y(), trajectoryPose.Rot().Yaw());
  }

  std::shared_ptr<FollowPathGoalHandle> replacedGoal;
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    replacedGoal = std::move(this->activeGoal_);
    this->activeGoal_ = goalHandle;
    this->targetPoses_ = std::move(waypoints);
    this->idx_ = 0;
    this->targetPose_ = this->targetPoses_.front();
    // Newest command wins: forget the last velocity command, so the actor stands still afterwards.
    this->commandedLinearVelocity_ = 0.0;
    this->commandedAngularVelocity_ = 0.0;
  }
  if (replacedGoal) {
    RCLCPP_INFO(this->rosNode_->get_logger(), "New follow_path goal: aborting the previous one");
    this->FinishGoal(replacedGoal, GoalOutcome::kAborted);
  }
  RCLCPP_INFO(this->rosNode_->get_logger(), "Following a path with %zu waypoints",
    goalHandle->get_goal()->path.poses.size());
}

void GazeboRosActorCommand::FinishGoal(
    const std::shared_ptr<FollowPathGoalHandle> &goalHandle, GoalOutcome outcome) {
  auto result = std::make_shared<FollowPath::Result>();
  try {
    switch (outcome) {
      case GoalOutcome::kSucceeded: goalHandle->succeed(result); break;
      case GoalOutcome::kAborted:   goalHandle->abort(result);   break;
      case GoalOutcome::kCanceled:  goalHandle->canceled(result); break;
    }
  } catch (const std::exception &e) {
    // Must not escape: this may run in Gazebo's update thread.
    ignerr << "Cannot end follow_path goal: " << e.what() << std::endl;
  }
}

bool GazeboRosActorCommand::PublishIsDue(const std::chrono::steady_clock::duration &simTime) {
  std::chrono::duration<double> sinceLastPublish = simTime - this->lastPublishTime_;
  if (sinceLastPublish.count() < 1.0 / std::max(0.1, this->posePublishRate_)) {
    return false;
  }
  this->lastPublishTime_ = simTime;
  return true;
}

void GazeboRosActorCommand::PublishPose(
    const gz::math::Pose3d &trajectoryPose, const std::chrono::steady_clock::duration &simTime) {
  if (!this->posePub_) {
    return;
  }

  // The trajectory pose is relative to the spawn pose; poseOffset_ turns it into the world frame.
  const gz::math::Pose3d worldPose = trajectoryPose + this->poseOffset_;
  geometry_msgs::msg::PoseStamped msg;
  // Simulation time, the same time base as /clock (nodes with use_sim_time).
  msg.header.stamp = rclcpp::Time(std::chrono::duration_cast<std::chrono::nanoseconds>(simTime).count(), RCL_ROS_TIME);
  msg.header.frame_id = "world";
  msg.pose.position.x = worldPose.Pos().X();
  msg.pose.position.y = worldPose.Pos().Y();
  msg.pose.position.z = worldPose.Pos().Z();
  msg.pose.orientation.w = worldPose.Rot().W();
  msg.pose.orientation.x = worldPose.Rot().X();
  msg.pose.orientation.y = worldPose.Rot().Y();
  msg.pose.orientation.z = worldPose.Rot().Z();
  this->posePub_->publish(msg);
}

void GazeboRosActorCommand::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) {

  IGN_PROFILE("GazeboRosActorCommand::PreUpdate");

  const double dt = std::chrono::duration<double>(_info.simTime - this->lastUpdate_).count();
  this->lastUpdate_ = _info.simTime;

  auto trajPoseComp = _ecm.Component<gz::sim::components::TrajectoryPose>(this->actorEntity_);
  if (nullptr == trajPoseComp) {
    return;  // Configure() did not finish, nothing to move
  }
  const gz::math::Pose3d currentPose = trajPoseComp->Data();

  // Only skips publishing when nothing is due; the actor must move in every update.
  const bool publishDue = this->PublishIsDue(_info.simTime);
  if (publishDue) {
    this->PublishPose(currentPose, _info.simTime);
  }

  gz::math::Pose3d newPose = currentPose;
  double distanceTraveled = 0.0;
  // The goal is ended / gets feedback after the lock is released (see FinishGoal()).
  std::shared_ptr<FollowPathGoalHandle> finishedGoal;
  GoalOutcome finishedGoalOutcome = GoalOutcome::kSucceeded;
  std::shared_ptr<FollowPathGoalHandle> feedbackGoal;
  auto feedback = std::make_shared<FollowPath::Feedback>();
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    if (this->activeGoal_ && this->activeGoal_->is_canceling()) {
      this->targetPoses_.clear();  // stop where the actor is
      finishedGoal = std::move(this->activeGoal_);
      this->activeGoal_ = nullptr;
      finishedGoalOutcome = GoalOutcome::kCanceled;
    }

    if (!this->targetPoses_.empty()) {
      distanceTraveled = this->MoveAlongPath(currentPose, dt, newPose);
    } else {
      distanceTraveled = this->MoveWithVelocity(currentPose, dt, newPose);
    }

    if (this->activeGoal_ && this->targetPoses_.empty()) {
      // MoveAlongPath() reached the last waypoint.
      finishedGoal = std::move(this->activeGoal_);
      this->activeGoal_ = nullptr;
      finishedGoalOutcome = GoalOutcome::kSucceeded;
    } else if (this->activeGoal_ && publishDue) {
      feedbackGoal = this->activeGoal_;
      feedback->distance_to_goal = this->RemainingPathLength(newPose);
      feedback->speed = this->linVelocity_;
    }
  }
  if (finishedGoal) {
    this->FinishGoal(finishedGoal, finishedGoalOutcome);
  }
  if (feedbackGoal) {
    feedbackGoal->publish_feedback(feedback);
  }

  *trajPoseComp = gz::sim::components::TrajectoryPose(newPose);

  _ecm.SetChanged(
    this->actorEntity_,
    gz::sim::components::TrajectoryPose::typeId,
    gz::sim::ComponentState::OneTimeChange);

  // Update actor bone trajectories based on animation time
  auto animTimeComp = _ecm.Component<gz::sim::components::AnimationTime>(this->actorEntity_);

  if (distanceTraveled > 0.0001) {
    auto animTime = animTimeComp->Data() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(distanceTraveled * this->animationFactor_)
      );

    *animTimeComp = gz::sim::components::AnimationTime(animTime);

    _ecm.SetChanged(
      this->actorEntity_,
      gz::sim::components::AnimationTime::typeId,
      gz::sim::ComponentState::OneTimeChange);
  }
}

double GazeboRosActorCommand::MoveAlongPath(
    const gz::math::Pose3d &currentPose, double dt, gz::math::Pose3d &newPose) {
  gz::math::Vector2d targetPos2d(this->targetPose_.X(), this->targetPose_.Y());
  gz::math::Vector2d currentPos2d(currentPose.Pos().X(), currentPose.Pos().Y());
  gz::math::Vector2d pos = targetPos2d - currentPos2d;

  if (pos.Length() < this->linTolerance_) {
    if (this->idx_ < static_cast<int>(this->targetPoses_.size()) - 1) {
      this->ChooseNewTarget();
      pos.X() = this->targetPose_.X() - currentPose.Pos().X();
      pos.Y() = this->targetPose_.Y() - currentPose.Pos().Y();
    } else {
      ignmsg << "Path completed - all waypoints reached" << std::endl;
      this->targetPoses_.clear();
      return 0.0;  // stand still, keep the current heading
    }
  }

  if (pos.Length() < 1e-9) {
    return 0.0;  // next waypoint equals the current position: no direction to walk in yet
  }
  pos = pos / pos.Length();
  newPose.Rot() = gz::math::Quaterniond(0, 0, std::atan2(pos.Y(), pos.X()));
  newPose.Pos().X() += pos.X() * this->linVelocity_ * dt;
  newPose.Pos().Y() += pos.Y() * this->linVelocity_ * dt;
  return this->linVelocity_ * dt;
}

double GazeboRosActorCommand::MoveWithVelocity(
    const gz::math::Pose3d &currentPose, double dt, gz::math::Pose3d &newPose) {
  if (std::abs(this->commandedLinearVelocity_) <= 0.001 &&
      std::abs(this->commandedAngularVelocity_) <= 0.001) {
    return 0.0;
  }
  const double yaw = currentPose.Rot().Euler().Z();
  const double dx = this->commandedLinearVelocity_ * std::cos(yaw) * dt;
  const double dy = this->commandedLinearVelocity_ * std::sin(yaw) * dt;

  newPose.Pos().X() += dx;
  newPose.Pos().Y() += dy;
  newPose.Rot() = gz::math::Quaterniond(0, 0, yaw + this->commandedAngularVelocity_ * dt);

  return std::sqrt(dx * dx + dy * dy);
}

double GazeboRosActorCommand::RemainingPathLength(const gz::math::Pose3d &currentPose) const {
  if (this->targetPoses_.empty()) {
    return 0.0;
  }
  // From the actor to the current target, then along the remaining waypoints.
  double length = std::hypot(this->targetPose_.X() - currentPose.Pos().X(),
                             this->targetPose_.Y() - currentPose.Pos().Y());
  for (size_t i = this->idx_ + 1; i < this->targetPoses_.size(); ++i) {
    length += std::hypot(this->targetPoses_[i].X() - this->targetPoses_[i - 1].X(),
                         this->targetPoses_[i].Y() - this->targetPoses_[i - 1].Y());
  }
  return length;
}

void GazeboRosActorCommand::ChooseNewTarget() {
  this->idx_++;

  if (this->idx_ < static_cast<int>(this->targetPoses_.size())) {
    this->targetPose_ = this->targetPoses_.at(this->idx_);
  }
}

IGNITION_ADD_PLUGIN(
  gazebo_ros_actor_plugin::GazeboRosActorCommand,
  gz::sim::System,
  GazeboRosActorCommand::ISystemConfigure,
  GazeboRosActorCommand::ISystemPreUpdate)

IGNITION_ADD_PLUGIN_ALIAS(
  gazebo_ros_actor_plugin::GazeboRosActorCommand,
  "gazebo_ros_actor_plugin::GazeboRosActorCommand")
