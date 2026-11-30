// BSD-3-Clause. Pedagogical "TEB-like" holonomic controller plugin for Nav2 Humble.
// Optimizes a short band of XY poses + positive time gaps via coordinate descent.
// It is NOT the original g2o Timed Elastic Band implementation.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace omni4_nav
{
struct Pt { double x, y; };
static double norm(Pt a, Pt b) { return std::hypot(a.x - b.x, a.y - b.y); }
static double clip(double v, double low, double high) {
  return std::min(high, std::max(low, v));
}
class OmniTebController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> /* tf */,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_ = parent;
    name_ = name;
    costmap_ros_ = costmap;
    auto node = node_.lock();
    if (!node || !costmap_ros_) {throw std::runtime_error("OmniTEB: invalid parent or costmap");}
    auto get = [&](const std::string & suffix, double value) {
      const auto key = name_ + "." + suffix;
      if (!node->has_parameter(key)) {node->declare_parameter(key, value);}
      double ret = value;
      node->get_parameter(key, ret);
      return ret;
    };
    max_vx_ = get("max_vx", .65);
    max_vy_ = get("max_vy", .65);
    max_w_ = get("max_w", 1.2);
    accel_ = get("max_accel", .8);
    lookahead_ = get("lookahead", 2.4);
    sample_radius_ = get("footprint_radius", .31);
    goal_xy_tol_ = get("goal_xy_tolerance", .24);
    dt_min_ = get("minimum_time_gap", .14);
    controller_dt_ = get("controller_dt", .10);
    RCLCPP_INFO(node->get_logger(),
      "OmniTEB (simplified research plugin): holonomic vx=%.2f vy=%.2f",
      max_vx_, max_vy_);
  }
  void cleanup() override {path_.poses.clear();}
  void activate() override {}
  void deactivate() override {}
  void setPlan(const nav_msgs::msg::Path & plan) override {path_ = plan;}
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    if (speed_limit <= 0.0) {speed_scale_ = 1.0;return;}
    speed_scale_ = percentage ? clip(speed_limit / 100.0, 0.05, 1.0) :
      clip(speed_limit / 0.85, 0.05, 1.0);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * /* checker */) override
  {
    auto node = node_.lock();
    if (!node || path_.poses.empty()) {
      throw nav2_core::PlannerException("OmniTEB: no global path or inactive node");
    }
    auto grid = costmap_ros_->getCostmap();
    if (!grid) {throw nav2_core::PlannerException("OmniTEB: no active local costmap");}
    const Pt current{pose.pose.position.x, pose.pose.position.y};
    const Pt goal{path_.poses.back().pose.position.x, path_.poses.back().pose.position.y};
    const double yaw = tf2::getYaw(pose.pose.orientation);
    const double goal_yaw = tf2::getYaw(path_.poses.back().pose.orientation);
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = node->now();
    cmd.header.frame_id = "base_link";
    if (norm(current, goal) < goal_xy_tol_) {
      cmd.twist.angular.z = clip(2.0 * std::atan2(
        std::sin(goal_yaw - yaw), std::cos(goal_yaw - yaw)),
        -max_w_ * speed_scale_, max_w_ * speed_scale_);
      return cmd;
    }

    const size_t N = 7;
    size_t closest = 0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_.poses.size(); ++i) {
      Pt pt{path_.poses[i].pose.position.x, path_.poses[i].pose.position.y};
      const double d = norm(pt, current);
      if (d < best_dist) {best_dist = d;closest = i;}
    }

    // Build an initial 7-node band from the global polyline.
    std::vector<Pt> pts; pts.reserve(N);
    pts.push_back(current);
    for (size_t i = 1; i < N; ++i) {
      pts.push_back(lookaheadPoint(closest, lookahead_ * i / (N - 1)));
    }
    const std::vector<Pt> reference = pts;
    std::vector<double> times(N - 1, dt_min_);
    for (size_t i = 0; i < N - 1; ++i) {
      times[i] = std::max(dt_min_, norm(pts[i], pts[i+1]) / 0.7);
    }

    auto objective = [&](const std::vector<Pt> & band,
                         const std::vector<double> & durations) {
      double c = 0.0;
      for (size_t i = 1; i < N - 1; ++i) {
        const double ddx = band[i+1].x - 2 * band[i].x + band[i-1].x;
        const double ddy = band[i+1].y - 2 * band[i].y + band[i-1].y;
        c += 0.60 * (ddx * ddx + ddy * ddy);
        const double route = norm(band[i], reference[i]);
        c += 0.30 * route * route;
      }
      for (size_t i = 0; i < N; ++i) {
        const double pen = localObstacleCost(band[i], grid);
        c += 125.0 * pen;
      }
      for (size_t i = 0; i < N - 1; ++i) {
        Pt mid{(band[i].x + band[i+1].x)/2,
               (band[i].y + band[i+1].y)/2};
        c += 125.0 * localObstacleCost(mid, grid);
        const double dt = std::max(dt_min_, durations[i]);
        const double speed = norm(band[i], band[i+1]) / dt;
        c += 0.32 * dt + 24.0 * std::pow(std::max(0.0, speed - 0.85), 2);
        if (i > 0) {
          const double prev = norm(band[i-1], band[i]) /
            std::max(dt_min_, durations[i-1]);
          const double accel = std::abs(speed-prev) /
            std::max(dt_min_, .5*(dt+durations[i-1]));
          c += 3.0*std::pow(std::max(0.0, accel-accel_),2);
        }
      }
      return c;
    };

    double best = objective(pts,times);
    double spatial_step = .15, time_step = .05;
    // Derivative-free local optimization. Deterministic iteration bound.
    for (int iteration = 0; iteration < 8; ++iteration) {
      for (size_t i = 1; i < N - 1; ++i) {
        for (int axis = 0; axis < 2; ++axis) {
          Pt previous = pts[i];
          for (int sign : {-1,1}) {
            pts[i] = previous;
            if (axis==0) {pts[i].x += sign * spatial_step;}
            else {pts[i].y += sign * spatial_step;}
            double val = objective(pts,times);
            if (val < best) {best=val; previous=pts[i];}
          }
          pts[i] = previous;
        }
      }
      for (size_t i=0;i<N-1;++i) {
        double prev=times[i];
        for (int sign : {-1,1}) {
          times[i]=std::max(dt_min_,prev+sign*time_step);
          const double val=objective(pts,times);
          if (val<best) {best=val;prev=times[i];}
        }
        times[i]=prev;
      }
      spatial_step*=.67;time_step*=.67;
    }
    // Hard safety check after optimization. Soft penalties alone are not safety.
    for (size_t i=0;i<N-1;++i) {
      for (int k=0;k<=5;++k) {
        double s=double(k)/5.0;
        Pt point{pts[i].x+(pts[i+1].x-pts[i].x)*s,
                 pts[i].y+(pts[i+1].y-pts[i].y)*s};
        if (localObstacleCost(point,grid)>.85) {
          throw nav2_core::PlannerException("OmniTEB: optimized trajectory not collision-free");
        }
      }
    }
    const double desired_world_x=(pts[1].x-current.x)/std::max(dt_min_,times[0]);
    const double desired_world_y=(pts[1].y-current.y)/std::max(dt_min_,times[0]);
    const double co=std::cos(yaw),si=std::sin(yaw);
    double vx=co*desired_world_x+si*desired_world_y;
    double vy=-si*desired_world_x+co*desired_world_y;
    // The robot is fully holonomic: velocity.y is allowed and used.
    vx=clip(vx,-max_vx_*speed_scale_,max_vx_*speed_scale_);
    vy=clip(vy,-max_vy_*speed_scale_,max_vy_*speed_scale_);
    vx=clip(vx,velocity.linear.x-accel_*controller_dt_,
                  velocity.linear.x+accel_*controller_dt_);
    vy=clip(vy,velocity.linear.y-accel_*controller_dt_,
                  velocity.linear.y+accel_*controller_dt_);
    const double max_linear=.85*speed_scale_;
    const double length=std::hypot(vx,vy);
    if (length>max_linear) {vx*=max_linear/length;vy*=max_linear/length;}
    cmd.twist.linear.x=vx;
    cmd.twist.linear.y=vy;
    cmd.twist.angular.z=clip(
      2.0*std::atan2(std::sin(goal_yaw-yaw),std::cos(goal_yaw-yaw)),
      -max_w_*speed_scale_,max_w_*speed_scale_);
    return cmd;
  }

private:
  Pt lookaheadPoint(size_t closest, double forward) const
  {
    if (closest>=path_.poses.size()-1) {
      return {path_.poses.back().pose.position.x,path_.poses.back().pose.position.y};
    }
    for (size_t j=closest;j+1<path_.poses.size();++j) {
      Pt a{path_.poses[j].pose.position.x,path_.poses[j].pose.position.y};
      Pt b{path_.poses[j+1].pose.position.x,path_.poses[j+1].pose.position.y};
      const double dist=norm(a,b);
      if (dist>=forward && dist>1e-7) {
        const double t=forward/dist;
        return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)};
      }
      forward-=dist;
    }
    return {path_.poses.back().pose.position.x,path_.poses.back().pose.position.y};
  }
  double localObstacleCost(Pt p, const nav2_costmap_2d::Costmap2D * grid) const
  {
    if (!grid) {return 1e3;}
    double cost=0.0;
    for (const auto & direction : std::vector<Pt>{
      {0,0},{sample_radius_,0},{-sample_radius_,0},
      {0,sample_radius_},{0,-sample_radius_}})
    {
      unsigned int mx=0,my=0;
      if (!grid->worldToMap(p.x+direction.x,p.y+direction.y,mx,my)) {return 1e3;}
      const unsigned char c=grid->getCost(mx,my);
      if (c==nav2_costmap_2d::NO_INFORMATION ||
          c>=nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {return 1e3;}
      cost += std::pow(double(c)/254.0,2);
    }
    return cost/5.0;
  }
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav_msgs::msg::Path path_;
  std::string name_;
  double max_vx_=.65,max_vy_=.65,max_w_=1.2;
  double accel_=.8,lookahead_=2.4,sample_radius_=.31;
  double goal_xy_tol_=.24,dt_min_=.14,controller_dt_=.10;
  double speed_scale_=1.0;
};
} // namespace omni4_nav
PLUGINLIB_EXPORT_CLASS(omni4_nav::OmniTebController, nav2_core::Controller)
