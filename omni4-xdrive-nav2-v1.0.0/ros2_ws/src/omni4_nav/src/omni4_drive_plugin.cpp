// BSD-3-Clause. Omni4 X-drive research plugin for Gazebo Classic 11.
// Converts body twist to a bounded wheel torque set through J^T and applies
// equivalent body wrench. IMPORTANT: ideal passive roller/contact approximation;
// rendered wheel spheres are not individually modeled omni rollers.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace gazebo
{
class Omni4Drive : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    base_ = model->GetLink("base_link");
    if (!base_) {
      gzerr << "[Omni4Drive] missing base_link\n";
      return;
    }
    for (size_t i = 0; i < 4; ++i) {
      joints_[i] = model->GetJoint(std::string("wheel_") + names_[i] + "_joint");
      if (!joints_[i]) {
        gzerr << "[Omni4Drive] missing wheel joint " << names_[i] << "\n";
        return;
      }
    }
    auto get = [&sdf](const std::string & key, double default_value) {
      return sdf->HasElement(key) ? sdf->Get<double>(key) : default_value;
    };
    mass_ = get("mass", 18.0);
    izz_ = get("yaw_inertia", 1.45);
    radius_ = get("wheel_radius", 0.075);
    lever_ = get("half_length", 0.26) + get("half_width", 0.22);
    torque_limit_ = get("max_wheel_torque", 1.8);
    kp_lin_ = get("linear_kp", 2.6);
    kp_yaw_ = get("angular_kp", 3.0);
    drag_ = get("drag_linear", 2.2);
    drag_yaw_ = get("drag_yaw", 0.2);
    timeout_ = get("command_timeout", 0.5);
    if (mass_ <= 0 || izz_ <= 0 || radius_ <= 0 || lever_ <= 0 || torque_limit_ <= 0) {
      gzerr << "[Omni4Drive] invalid vehicle physical parameters\n";
      return;
    }
    const double k = 1.0 / (std::sqrt(2.0) * radius_);
    J_ = {{{k, -k, -k * lever_}, {k, k, k * lever_},
           {k, k, -k * lever_}, {k, -k, k * lever_}}};
    // Columns of J are mutually orthogonal for this symmetric X-drive.
    for (int axis = 0; axis < 3; ++axis) {
      gram_[axis] = 0.0;
      for (int i = 0; i < 4; ++i) {
        gram_[axis] += J_[i][axis] * J_[i][axis];
      }
    }
    node_ = gazebo_ros::Node::Get(sdf);
    command_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10), [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> guard(mutex_);
        cmd_ = {std::clamp(msg->linear.x, -0.85, 0.85),
                std::clamp(msg->linear.y, -0.85, 0.85),
                std::clamp(msg->angular.z, -1.2, 1.2)};
        last_command_ = model_->GetWorld()->SimTime().Double();
      });
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    wheel_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("/omni4/wheel_state", 10);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    last_command_ = model_->GetWorld()->SimTime().Double();
    last_update_ = last_command_;
    update_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&Omni4Drive::Update, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(),
      "Omni4 X-drive: 4 virtual roller wheels, mass %.1f kg, r %.3f m, torque %.2f Nm",
      mass_, radius_, torque_limit_);
  }

private:
  void Update(const common::UpdateInfo & info)
  {
    double t = info.simTime.Double();
    if (t < last_update_) {
      last_update_ = t;
    }
    const double dt = t - last_update_;
    if (dt <= 0.0) {return;}
    last_update_ = t;

    std::array<double, 3> cmd;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      cmd = (t - last_command_ <= timeout_) ? cmd_ : std::array<double, 3>{0, 0, 0};
    }
    const auto body_vel = base_->RelativeLinearVel();
    const auto body_angular = base_->RelativeAngularVel();
    const double vx = body_vel.X(), vy = body_vel.Y(), wz = body_angular.Z();
    const std::array<double, 3> state{{vx, vy, wz}};
    const std::array<double, 3> accel{{
      std::clamp(kp_lin_ * (cmd[0] - vx), -0.85, 0.85),
      std::clamp(kp_lin_ * (cmd[1] - vy), -0.85, 0.85),
      std::clamp(kp_yaw_ * (cmd[2] - wz), -1.4, 1.4)
    }};
    // Wrench that would induce the desired body accelerations; coriolis term
    // accounts for body-frame vx/vy; positive yaw is counterclockwise.
    const std::array<double, 3> desired{{
      mass_ * (accel[0] - wz * vy) + drag_ * vx,
      mass_ * (accel[1] + wz * vx) + drag_ * vy,
      izz_ * accel[2] + drag_yaw_ * wz
    }};
    std::array<double, 4> torques{};
    double peak = 0.0;
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 3; ++j) {
        torques[i] += J_[i][j] * desired[j] / gram_[j];
      }
      peak = std::max(peak, std::abs(torques[i]));
    }
    const double scale = std::max(1.0, peak / torque_limit_);
    std::array<double, 3> actual{{0, 0, 0}};
    for (int i = 0; i < 4; ++i) {
      torques[i] /= scale;
      for (int j = 0; j < 3; ++j) {
        actual[j] += J_[i][j] * torques[i];
      }
      // Wheel rotational velocity is a visualization/telemetry proxy;
      // traction is applied using the generalized body wrench below.
      double spin = 0.0;
      for (int j = 0; j < 3; ++j) {
        spin += J_[i][j] * state[j];
      }
      joints_[i]->SetVelocity(0, spin);
    }
    base_->AddRelativeForce(ignition::math::Vector3d(
      actual[0] - drag_ * vx, actual[1] - drag_ * vy, 0.0));
    base_->AddRelativeTorque(ignition::math::Vector3d(0, 0, actual[2] - drag_yaw_ * wz));

    if (t - last_pub_ < 0.02) {return;}
    last_pub_ = t;
    const auto pose = base_->WorldPose();
    const auto q = pose.Rot();
    const auto stamp = node_->now();
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = q.X();
    odom.pose.pose.orientation.y = q.Y();
    odom.pose.pose.orientation.z = q.Z();
    odom.pose.pose.orientation.w = q.W();
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = wz;
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = pose.Pos().X();
    tf.transform.translation.y = pose.Pos().Y();
    tf.transform.translation.z = pose.Pos().Z();
    tf.transform.rotation = odom.pose.pose.orientation;
    broadcaster_->sendTransform(tf);

    sensor_msgs::msg::JointState wheels;
    wheels.header.stamp = stamp;
    for (int i = 0; i < 4; ++i) {
      wheels.name.push_back(std::string("wheel_") + names_[i] + "_joint");
      wheels.position.push_back(joints_[i]->Position(0));
      wheels.velocity.push_back(joints_[i]->GetVelocity(0));
      wheels.effort.push_back(torques[i]);  // virtual traction torque
    }
    wheel_pub_->publish(wheels);
  }

  physics::ModelPtr model_;
  physics::LinkPtr base_;
  std::array<physics::JointPtr, 4> joints_{};
  const std::array<std::string, 4> names_{{"fl", "fr", "rl", "rr"}};
  std::array<std::array<double, 3>, 4> J_{};
  std::array<double, 3> gram_{{1,1,1}};
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheel_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  std::array<double, 3> cmd_{{0,0,0}};
  double last_command_=0, last_update_=0, last_pub_=0;
  double mass_=18, izz_=1.45, radius_=0.075, lever_=0.48;
  double torque_limit_=1.8, kp_lin_=2.6, kp_yaw_=3.0;
  double drag_=2.2, drag_yaw_=0.2, timeout_=0.5;
};
GZ_REGISTER_MODEL_PLUGIN(Omni4Drive)
}  // namespace gazebo
