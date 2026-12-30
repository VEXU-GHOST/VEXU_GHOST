// The drivable robot: motor-limited tank drive, lift, and claw.
//
// Topics (namespace /cv_sim):
//   in   cmd_vel  geometry_msgs/Twist   linear.x m/s, angular.z rad/s
//   in   lift     std_msgs/Float64      -1 (down) .. 1 (up)
//   in   claw     std_msgs/String       "toggle" | "flip"
//   out  camera_pose  geometry_msgs/PoseStamped   robot camera in the world
//   out  robot_state  std_msgs/String             JSON: lift height, held piece
//
// Grasping by friction is unreliable in Gazebo, so the claw welds the piece it closes on to
// the lift with a fixed joint and lets physics take over again on release.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

namespace ghost_cv_sim
{
using ignition::math::Pose3d;
using ignition::math::Quaterniond;
using ignition::math::Vector3d;

class RobotPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    node_ = gazebo_ros::Node::Get(sdf);
    left_ = model->GetJoint("left_wheel_joint");
    right_ = model->GetJoint("right_wheel_joint");
    lift_ = model->GetJoint("lift_joint");
    carriage_ = model->GetLink("carriage");
    chassis_ = model->GetLink("chassis");
    if (!left_ || !right_ || !lift_ || !carriage_ || !chassis_) {
      RCLCPP_FATAL(node_->get_logger(), "robot model is missing a joint or link");
      return;
    }
    radius_ = sdf->Get<double>("wheel_radius");
    track_ = sdf->Get<double>("track_width");
    free_speed_ = sdf->Get<double>("wheel_free_speed");
    stall_torque_ = sdf->Get<double>("side_stall_torque");
    lift_speed_ = sdf->Get<double>("lift_speed");
    lift_force_ = sdf->Get<double>("lift_force");
    lift_travel_ = sdf->Get<double>("lift_travel");
    claw_ = sdf->Get<Vector3d>("claw_offset");     // from the chassis origin, lift down
    camera_ = sdf->Get<Pose3d>("camera_pose");     // from the chassis origin
    if (sdf->HasElement("socket")) {
      for (auto e = sdf->GetElement("socket"); e; e = e->GetNextElement("socket")) {
        sockets_.push_back(e->Get<Vector3d>());    // where a pin's centre rests in each goal
      }
    }

    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/cv_sim/cmd_vel", 5, [this](geometry_msgs::msg::Twist::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        v_ = m->linear.x;
        w_ = m->angular.z;
        cmd_time_ = world_->SimTime();
      });
    lift_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/cv_sim/lift", 5, [this](std_msgs::msg::Float64::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        lift_cmd_ = std::clamp(m->data, -1.0, 1.0);
        lift_time_ = world_->SimTime();
      });
    claw_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/cv_sim/claw", 5, [this](std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        claw_cmd_ = m->data;
      });
    pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/cv_sim/camera_pose", 50);
    state_pub_ = node_->create_publisher<std_msgs::msg::String>("/cv_sim/robot_state", 5);
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&RobotPlugin::OnUpdate, this));
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Release(false);
    v_ = w_ = lift_cmd_ = 0.0;
    claw_cmd_.clear();
    sleep_pieces_ = true;
    cmd_time_ = lift_time_ = last_pub_ = gazebo::common::Time();
  }

private:
  // DC motor: available torque falls off linearly with speed.
  void DriveSide(const gazebo::physics::JointPtr & joint, double target)
  {
    const double speed = joint->GetVelocity(0);
    const double error = target - speed;
    const double direction = error >= 0 ? 1.0 : -1.0;
    const double with_motion = std::max(0.0, direction * speed) / free_speed_;
    const double available = stall_torque_ * std::max(0.0, 1.0 - with_motion);
    joint->SetForce(0, std::clamp(0.25 * error, -available, available));
  }

  void OnUpdate()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = world_->SimTime();
    // The field starts at rest. Left awake, the stacked pieces slow the whole sim to a crawl
    // for several seconds; asleep, each one wakes when something touches it.
    if (sleep_pieces_) {
      sleep_pieces_ = false;
      lift_->SetPosition(0, 0.0);     // a world reset leaves the lift wherever it was
      for (const auto & m : world_->Models()) {
        if (IsPiece(m->GetName())) {m->GetLink("link")->SetEnabled(false);}
      }
    }
    // Stop if the driver station goes quiet.
    const bool driving = (now - cmd_time_).Double() < 0.5;
    const double v = driving ? v_ : 0.0, w = driving ? w_ : 0.0;
    DriveSide(left_, (v - w * track_ / 2) / radius_);
    DriveSide(right_, (v + w * track_ / 2) / radius_);

    double lift = (now - lift_time_).Double() < 0.5 ? lift_cmd_ : 0.0;
    const double height = lift_->Position(0);
    if ((height >= lift_travel_ && lift > 0) || (height <= 0.0 && lift < 0)) {lift = 0.0;}
    lift_->SetParam("fmax", 0, lift_force_);
    lift_->SetParam("vel", 0, lift * lift_speed_);

    if (!claw_cmd_.empty()) {
      if (claw_cmd_ == "toggle") {
        if (held_) {Release(true);} else {Grab();}
      } else if (claw_cmd_ == "flip" && held_ && held_is_pin_ && stack_.empty()) {
        flipped_ = !flipped_;
        Weld(held_);
      }
      claw_cmd_.clear();
    }

    if ((now - last_pub_).Double() >= 1.0 / 30.0) {
      last_pub_ = now;
      Publish(now);
    }
  }

  Pose3d ClawPose() const
  {
    const Pose3d base = chassis_->WorldPose();
    const Vector3d offset = claw_ + Vector3d(0, 0, lift_->Position(0));
    const double yaw = base.Rot().Yaw();
    return Pose3d(base.Pos() + base.Rot().RotateVector(offset), Quaterniond(0, 0, yaw));
  }

  static bool IsPiece(const std::string & name) {return name.rfind("piece_", 0) == 0;}
  static bool IsPin(const gazebo::physics::ModelPtr & m) {return m->GetName().find("_pin") != std::string::npos;}

  static double Upright(const Pose3d & pose)
  {
    return std::abs(pose.Rot().RotateVector(Vector3d::UnitZ).Z());
  }

  // Pieces nested on top of `base` (a pin in a cup, a cup on that pin, ...), lowest first.
  std::vector<gazebo::physics::ModelPtr> StackOn(const gazebo::physics::ModelPtr & base) const
  {
    std::vector<gazebo::physics::ModelPtr> stack;
    gazebo::physics::ModelPtr below = base;
    while (below && Upright(below->WorldPose()) > 0.85) {
      const Vector3d from = below->WorldPose().Pos();
      gazebo::physics::ModelPtr above;
      double lowest = 0.175;      // two nested pieces are never further apart than this
      for (const auto & m : world_->Models()) {
        if (!IsPiece(m->GetName()) || m == below || Upright(m->WorldPose()) < 0.85) {continue;}
        const Vector3d d = m->WorldPose().Pos() - from;
        if (std::hypot(d.X(), d.Y()) < 0.04 && d.Z() > 0.03 && d.Z() < lowest) {
          above = m;
          lowest = d.Z();
        }
      }
      if (above) {stack.push_back(above);}
      below = above;
    }
    return stack;
  }

  // Move the held piece and everything stacked on it as one rigid body.
  void MoveStack(const Pose3d & to)
  {
    const Pose3d from = held_->WorldPose();
    const Quaterniond turn = to.Rot() * from.Rot().Inverse();
    std::vector<gazebo::physics::ModelPtr> all{held_};
    all.insert(all.end(), stack_.begin(), stack_.end());
    for (const auto & m : all) {
      const Pose3d pose = m->WorldPose();
      m->SetWorldPose(Pose3d(to.Pos() + turn.RotateVector(pose.Pos() - from.Pos()), turn * pose.Rot()));
    }
  }

  void Grab()
  {
    const Vector3d claw = ClawPose().Pos();
    gazebo::physics::ModelPtr best;
    double best_distance = 1e9;
    for (const auto & m : world_->Models()) {
      if (!IsPiece(m->GetName())) {continue;}
      const Vector3d d = m->WorldPose().Pos() - claw;
      if (std::hypot(d.X(), d.Y()) > 0.08 || std::abs(d.Z()) > 0.09) {continue;}
      if (d.Length() < best_distance) {best = m; best_distance = d.Length();}
    }
    if (!best) {return;}
    held_is_pin_ = IsPin(best);
    // Keep a pin the same way up as it was; a lying pin is stood up, as a wrist would.
    flipped_ = best->WorldPose().Rot().RotateVector(Vector3d::UnitZ).Z() < -0.3;
    stack_ = StackOn(best);
    // Wake whatever was resting on or against it, so nothing is left hanging in the air.
    const Vector3d from = best->WorldPose().Pos();
    for (const auto & m : world_->Models()) {
      if (IsPiece(m->GetName()) && (m->WorldPose().Pos() - from).Length() < 0.25) {
        m->GetLink("link")->SetEnabled(true);
      }
    }
    // The claw takes hold at the height it is at; it does not pull the piece down through the floor.
    grip_ = std::max(from.Z(), kHalf + 0.004) - claw.Z();
    Weld(best);
  }

  void Weld(gazebo::physics::ModelPtr piece)
  {
    Detach();
    held_ = piece;
    const Pose3d claw = ClawPose();
    Quaterniond rotation = claw.Rot();
    if (held_is_pin_ && flipped_) {rotation = rotation * Quaterniond(IGN_PI, 0, 0);}
    MoveStack(Pose3d(claw.Pos() + Vector3d(0, 0, grip_), rotation));
    // Each piece is fixed to the one below, so they ride together without pushing each other apart.
    gazebo::physics::LinkPtr parent = carriage_;
    gazebo::physics::ModelPtr owner = model_;
    std::vector<gazebo::physics::ModelPtr> all{held_};
    all.insert(all.end(), stack_.begin(), stack_.end());
    for (const auto & m : all) {
      auto link = m->GetLink("link");
      link->SetAutoDisable(false);
      link->SetEnabled(true);
      link->SetLinearVel(Vector3d::Zero);
      link->SetAngularVel(Vector3d::Zero);
      link->SetGravityMode(false);
      auto joint = world_->Physics()->CreateJoint("fixed", owner);
      joint->Load(parent, link, Pose3d());
      joint->Init();
      joints_.push_back(joint);
      parent = link;
      owner = m;
    }
  }

  void Detach()
  {
    for (auto it = joints_.rbegin(); it != joints_.rend(); ++it) {
      (*it)->Detach();
      (*it)->Fini();
    }
    joints_.clear();
  }

  void Release(bool allow_seat)
  {
    if (!held_) {return;}
    const Vector3d velocity = carriage_->WorldLinearVel();
    Detach();
    const bool seated = allow_seat && held_is_pin_ && stack_.empty() && Seat();
    // Nothing is let go of perfectly level: the higher the drop, the more it tumbles.
    const double drop = std::max(0.0, held_->WorldPose().Pos().Z() - kHalf);
    Vector3d spin = Vector3d::Zero;
    if (allow_seat && !seated && drop > 0.03) {
      std::uniform_real_distribution<double> turn(-IGN_PI, IGN_PI), amount(0.5, 1.0);
      const double height = std::min(drop, 0.5), heading = turn(random_);
      const Vector3d axis(std::cos(heading), std::sin(heading), 0);
      const Pose3d pose = held_->WorldPose();
      MoveStack(Pose3d(pose.Pos(), Quaterniond(axis, amount(random_) * (0.15 + 1.7 * height)) * pose.Rot()));
      spin = axis * amount(random_) * 8.0 * height;
    }
    std::vector<gazebo::physics::ModelPtr> all{held_};
    all.insert(all.end(), stack_.begin(), stack_.end());
    for (const auto & m : all) {
      auto link = m->GetLink("link");
      link->SetGravityMode(true);
      link->SetEnabled(true);
      if (!seated) {
        link->SetLinearVel(velocity);
        link->SetAngularVel(spin);
      }
      link->SetAutoDisable(true);
    }
    stack_.clear();
    held_.reset();
  }

  // Alignment assist: a pin released just above a goal or an empty upright cup drops into it.
  bool Seat()
  {
    const Pose3d pose = held_->WorldPose();
    std::vector<Vector3d> targets = sockets_;
    for (const auto & m : world_->Models()) {
      if (!IsPiece(m->GetName()) || IsPin(m) || m == held_) {continue;}
      const Pose3d cup = m->WorldPose();
      if (std::abs(cup.Rot().RotateVector(Vector3d::UnitZ).Z()) > 0.95) {
        targets.push_back(cup.Pos() + Vector3d(0, 0, 0.0855));
      }
    }
    for (const auto & t : targets) {
      const Vector3d d = pose.Pos() - t;
      if (std::hypot(d.X(), d.Y()) > 0.05 || d.Z() < -0.02 || d.Z() > 0.07 || Occupied(t)) {continue;}
      const Quaterniond upright(flipped_ ? IGN_PI : 0, 0, pose.Rot().Yaw());
      held_->SetWorldPose(Pose3d(t + Vector3d(0, 0, 0.002), upright));
      held_->GetLink("link")->SetLinearVel(Vector3d::Zero);
      held_->GetLink("link")->SetAngularVel(Vector3d::Zero);
      return true;
    }
    return false;
  }

  bool Occupied(const Vector3d & spot) const
  {
    for (const auto & m : world_->Models()) {
      if (IsPiece(m->GetName()) && IsPin(m) && m != held_ && (m->WorldPose().Pos() - spot).Length() < 0.05) {
        return true;
      }
    }
    return false;
  }

  void Publish(const gazebo::common::Time & now)
  {
    const Pose3d camera = camera_ + chassis_->WorldPose();   // ignition: child + parent
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp.sec = now.sec;
    pose.header.stamp.nanosec = now.nsec;
    pose.header.frame_id = "world";
    pose.pose.position.x = camera.Pos().X();
    pose.pose.position.y = camera.Pos().Y();
    pose.pose.position.z = camera.Pos().Z();
    pose.pose.orientation.x = camera.Rot().X();
    pose.pose.orientation.y = camera.Rot().Y();
    pose.pose.orientation.z = camera.Rot().Z();
    pose.pose.orientation.w = camera.Rot().W();
    pose_pub_->publish(pose);
    std::ostringstream json;
    json << "{\"lift\": " << lift_->Position(0) << ", \"held\": \""
         << (held_ ? held_->GetName() : std::string()) << "\", \"robot\": ";
    const Pose3d base = model_->WorldPose();
    json << "[" << base.Pos().X() << ", " << base.Pos().Y() << ", " << base.Pos().Z() << ", "
         << base.Rot().X() << ", " << base.Rot().Y() << ", " << base.Rot().Z() << ", " << base.Rot().W() << "]}";
    std_msgs::msg::String state;
    state.data = json.str();
    state_pub_->publish(state);
  }

  std::mutex mutex_;
  gazebo::physics::ModelPtr model_, held_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::JointPtr left_, right_, lift_;
  std::vector<gazebo::physics::JointPtr> joints_;
  std::vector<gazebo::physics::ModelPtr> stack_;
  std::mt19937 random_{std::random_device{}()};
  double grip_{0};
  static constexpr double kHalf = 0.0825;      // half the length of a pin or cup
  gazebo::physics::LinkPtr carriage_, chassis_;
  gazebo::event::ConnectionPtr update_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr lift_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr claw_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  std::vector<Vector3d> sockets_;
  Vector3d claw_;
  Pose3d camera_;
  std::string claw_cmd_;
  double radius_{0.035}, track_{0.32}, free_speed_{60}, stall_torque_{1.5};
  double lift_speed_{0.35}, lift_force_{80}, lift_travel_{0.6};
  double v_{0}, w_{0}, lift_cmd_{0};
  bool held_is_pin_{false}, flipped_{false}, sleep_pieces_{true};
  gazebo::common::Time cmd_time_, lift_time_, last_pub_;
};

GZ_REGISTER_MODEL_PLUGIN(RobotPlugin)
}  // namespace ghost_cv_sim
