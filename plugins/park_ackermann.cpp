// Real-physics 4-wheel Ackermann drive plugin for PK-03 park patrol rover.
// Uses ODE implicit joint velocity servos (fmax + vel) for rock-solid steering
// and wheel rolling without spring/damper instability.
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/gazebo.hh>
#include <gazebo_ros/node.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace gazebo {

class ParkAckermannPlugin : public ModelPlugin {
public:
  ParkAckermannPlugin() = default;
  ~ParkAckermannPlugin() override {
    update_conn_.reset();
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    world_ = model_->GetWorld();
    base_link_ = model_->GetLink("base_link");

    fl_steer_ = model_->GetJoint("fl_steer_joint");
    fr_steer_ = model_->GetJoint("fr_steer_joint");
    fl_wheel_ = model_->GetJoint("fl_wheel_joint");
    fr_wheel_ = model_->GetJoint("fr_wheel_joint");
    rl_wheel_ = model_->GetJoint("rl_wheel_joint");
    rr_wheel_ = model_->GetJoint("rr_wheel_joint");
    lidar_turret_ = model_->GetJoint("lidar_turret_joint");

    if (!base_link_ || !fl_steer_ || !fr_steer_ ||
        !fl_wheel_ || !fr_wheel_ || !rl_wheel_ || !rr_wheel_) {
      gzerr << "[ParkAckermann] Missing required link or joint(s)!\n";
      return;
    }

    ros_node_ = gazebo_ros::Node::Get(sdf);
    cmd_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        v_cmd_ = std::clamp(msg->linear.x, -0.8, kMaxSpeed);
        w_cmd_ = msg->angular.z;
        last_cmd_time_ = world_->SimTime().Double();
      });

    odom_pub_ = ros_node_->create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    js_pub_ = ros_node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 20);
    tel_pub_ = ros_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "vehicle/telemetry", 20);

    last_update_time_ = world_->SimTime().Double();
    last_cmd_time_ = last_update_time_;
    last_pub_time_ = last_update_time_ - 1.0;

    update_conn_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo &info) { OnUpdate(info); });

    gzmsg << "[ParkAckermann] Loaded PK-03 real-physics Ackermann plugin.\n";
  }

private:
  static constexpr double kWheelbase = 0.56;     // m
  static constexpr double kTrack = 0.54;         // m
  static constexpr double kWheelRadius = 0.135;  // m
  static constexpr double kMaxSteer = 0.48;      // rad (~27.5 deg)
  static constexpr double kMaxSteerRate = 1.8;   // rad/s
  static constexpr double kMaxSpeed = 1.6;       // m/s
  static constexpr double kMaxAccel = 1.2;       // m/s^2
  static constexpr double kCmdTimeout = 0.5;     // s
  static constexpr double kPubPeriod = 0.02;     // 50 Hz

  void OnUpdate(const common::UpdateInfo &info) {
    const double now = info.simTime.Double();
    double dt = now - last_update_time_;
    if (dt <= 0.0) {
      return;
    }
    if (dt > 0.05) {
      dt = 0.05;
    }
    last_update_time_ = now;

    double v_target = 0.0;
    double w_target = 0.0;
    double cmd_age = 0.0;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      v_target = v_cmd_;
      w_target = w_cmd_;
      cmd_age = now - last_cmd_time_;
    }

    if (cmd_age > kCmdTimeout) {
      v_target = 0.0;
      w_target = 0.0;
    }

    double delta_target = delta_cur_;
    if (std::abs(v_target) > 0.05) {
      const double sign = (v_target >= 0.0) ? 1.0 : -1.0;
      delta_target = std::atan2(kWheelbase * w_target, std::abs(v_target)) * sign;
      delta_target = std::clamp(delta_target, -kMaxSteer, kMaxSteer);
    } else if (std::abs(w_target) > 0.01) {
      // Allow pre-steering smoothly while stationary
      delta_target = std::clamp(w_target, -kMaxSteer, kMaxSteer);
    } else if (cmd_age > kCmdTimeout) {
      delta_target = 0.0;
    } else {
      delta_target = 0.0;
    }

    // Rate-limit steering angle and linear speed for realistic vehicle dynamics
    const double max_d_step = kMaxSteerRate * dt;
    delta_cur_ += std::clamp(delta_target - delta_cur_, -max_d_step, max_d_step);

    const double max_v_step = kMaxAccel * dt;
    v_cur_ += std::clamp(v_target - v_cur_, -max_v_step, max_v_step);

    // True Ackermann geometry: inner front wheel steers sharper than outer
    const double t = std::tan(delta_cur_);
    const double delta_fl = std::atan2(kWheelbase * t, kWheelbase - 0.5 * kTrack * t);
    const double delta_fr = std::atan2(kWheelbase * t, kWheelbase + 0.5 * kTrack * t);

    const double q_fl = fl_steer_->Position(0);
    const double q_fr = fr_steer_->Position(0);

    fl_steer_->SetParam("fmax", 0, 30.0);
    fl_steer_->SetParam("vel", 0, std::clamp(10.0 * (delta_fl - q_fl), -3.5, 3.5));
    fr_steer_->SetParam("fmax", 0, 30.0);
    fr_steer_->SetParam("vel", 0, std::clamp(10.0 * (delta_fr - q_fr), -3.5, 3.5));

    // Exact instantaneous-center rolling speeds for all 4 wheels (+Y axis: +omega => +X roll)
    const double w_actual = v_cur_ * t / kWheelbase;
    const double v_rl = v_cur_ - 0.5 * kTrack * w_actual;
    const double v_rr = v_cur_ + 0.5 * kTrack * w_actual;
    const double v_fl = v_rl / std::max(0.5, std::cos(delta_fl));
    const double v_fr = v_rr / std::max(0.5, std::cos(delta_fr));

    fl_wheel_->SetParam("fmax", 0, 20.0);
    fl_wheel_->SetParam("vel", 0, v_fl / kWheelRadius);
    fr_wheel_->SetParam("fmax", 0, 20.0);
    fr_wheel_->SetParam("vel", 0, v_fr / kWheelRadius);
    rl_wheel_->SetParam("fmax", 0, 20.0);
    rl_wheel_->SetParam("vel", 0, v_rl / kWheelRadius);
    rr_wheel_->SetParam("fmax", 0, 20.0);
    rr_wheel_->SetParam("vel", 0, v_rr / kWheelRadius);

    if (lidar_turret_) {
      lidar_turret_->SetParam("fmax", 0, 0.5);
      lidar_turret_->SetParam("vel", 0, 10.0);
    }

    if (now - last_pub_time_ >= kPubPeriod) {
      last_pub_time_ = now;
      PublishState(info.simTime);
    }
  }

  void PublishState(const common::Time &sim_time) {
    const auto pose = base_link_->WorldPose();
    const auto v_world = base_link_->WorldLinearVel();
    const auto w_world = base_link_->WorldAngularVel();
    const auto q_inv = pose.Rot().Inverse();
    const auto v_body = q_inv.RotateVector(v_world);
    const auto w_body = q_inv.RotateVector(w_world);

    rclcpp::Time stamp(sim_time.sec, sim_time.nsec);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();
    odom.twist.twist.linear.x = v_body.X();
    odom.twist.twist.linear.y = v_body.Y();
    odom.twist.twist.linear.z = v_body.Z();
    odom.twist.twist.angular.x = w_body.X();
    odom.twist.twist.angular.y = w_body.Y();
    odom.twist.twist.angular.z = w_body.Z();
    odom_pub_->publish(odom);

    const double q_fl = fl_steer_->Position(0);
    const double q_fr = fr_steer_->Position(0);
    const double w_fl = fl_wheel_->GetVelocity(0);
    const double w_fr = fr_wheel_->GetVelocity(0);
    const double w_rl = rl_wheel_->GetVelocity(0);
    const double w_rr = rr_wheel_->GetVelocity(0);

    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = {
      "fl_steer_joint", "fr_steer_joint",
      "fl_wheel_joint", "fr_wheel_joint",
      "rl_wheel_joint", "rr_wheel_joint"
    };
    js.position = {
      q_fl, q_fr,
      fl_wheel_->Position(0), fr_wheel_->Position(0),
      rl_wheel_->Position(0), rr_wheel_->Position(0)
    };
    js.velocity = {
      fl_steer_->GetVelocity(0), fr_steer_->GetVelocity(0),
      w_fl, w_fr, w_rl, w_rr
    };
    if (lidar_turret_) {
      js.name.push_back("lidar_turret_joint");
      js.position.push_back(lidar_turret_->Position(0));
      js.velocity.push_back(lidar_turret_->GetVelocity(0));
    }
    js_pub_->publish(js);

    std_msgs::msg::Float64MultiArray tel;
    tel.data = {
      sim_time.Double(),
      pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z(),
      pose.Rot().Roll(), pose.Rot().Pitch(), pose.Rot().Yaw(),
      v_body.X(), v_body.Y(), w_body.Z(),
      q_fl, q_fr,
      w_fl, w_fr, w_rl, w_rr,
      delta_cur_, v_cur_
    };
    tel_pub_->publish(tel);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr base_link_;
  physics::JointPtr fl_steer_, fr_steer_, fl_wheel_, fr_wheel_, rl_wheel_, rr_wheel_, lidar_turret_;
  event::ConnectionPtr update_conn_;

  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr tel_pub_;

  std::mutex mtx_;
  double v_cmd_ = 0.0;
  double w_cmd_ = 0.0;
  double last_cmd_time_ = 0.0;
  double last_update_time_ = 0.0;
  double last_pub_time_ = 0.0;
  double delta_cur_ = 0.0;
  double v_cur_ = 0.0;
};

GZ_REGISTER_MODEL_PLUGIN(ParkAckermannPlugin)

}  // namespace gazebo
