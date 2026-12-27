#include "mppi.hpp"
#include <nav2_core/controller.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace regression {
class Controller : public nav2_core::Controller {
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  std::unique_ptr<MPPI> mppi_;
  nav_msgs::msg::Path plan_;
  Config cfg_;
  double limit_;
  Control last_{};

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& owner,
                 std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    auto node=owner.lock();
    tf_=tf;
    map_=map;
    auto read=[&](std::string key,auto& value) {
      const auto param=name+"."+key;
      if (!node->has_parameter(param)) node->declare_parameter(param,value);
      node->get_parameter(param,value);
    };
    read("samples",cfg_.samples);
    read("horizon",cfg_.horizon);
    read("seed",cfg_.seed);
    read("wheelbase",cfg_.wheelbase);
    read("max_speed",cfg_.max_speed);
    read("max_steering",cfg_.max_steering);
    read("steering_rate",cfg_.steering_rate);
    read("speed_noise",cfg_.speed_noise);
    read("steering_noise",cfg_.steering_noise);
    read("temperature",cfg_.temperature);
    cfg_.dt=1.0/node->get_parameter("controller_frequency").as_double();
    limit_=cfg_.max_speed;
    mppi_=std::make_unique<MPPI>(cfg_);
  }
  void activate() override { reset(); }
  void deactivate() override { reset(); }
  void cleanup() override { plan_={}; mppi_.reset(); map_.reset(); tf_.reset(); }
  void reset() override { last_={}; if(mppi_) mppi_->reset(); }
  void setPlan(const nav_msgs::msg::Path& path) override { plan_=path; }
  void setSpeedLimit(const double& speed, const bool& percentage) override {
    limit_=speed==0 ? cfg_.max_speed : percentage ? cfg_.max_speed*speed/100 : speed;
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose, const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker*) override {
    if (plan_.poses.empty()) throw nav2_core::InvalidPath("Missing global plan");
    const auto frame=map_->getGlobalFrameID();
    if (pose.header.frame_id!=frame) throw nav2_core::ControllerTFError("Local pose frame mismatch");
    std::vector<Pose> points;
    try {
      auto transform=tf_->lookupTransform(frame,plan_.header.frame_id,tf2::TimePointZero);
      for(const auto& waypoint:plan_.poses) {
        geometry_msgs::msg::PoseStamped local;
        tf2::doTransform(waypoint,local,transform);
        auto& p=local.pose;
        points.push_back({p.position.x,p.position.y,tf2::getYaw(p.orientation)});
      }
    } catch (const tf2::TransformException& e) { throw nav2_core::ControllerTFError(e.what()); }

    // Snapshot one inflated local costmap, release the update thread before sampling.
    nav2_costmap_2d::Costmap2D snapshot;
    {
      auto* live=map_->getCostmap();
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*live->getMutex());
      snapshot=*live;
    }
    auto grid=[&](double x,double y) {
      unsigned int a,b;
      if (!snapshot.worldToMap(x,y,a,b) || snapshot.getCost(a,b)>=253)
        return std::numeric_limits<double>::infinity();
      return snapshot.getCost(a,b)/252.;
    };
    const auto& p=pose.pose;
    last_.speed=std::max(0.,velocity.linear.x);
    try {
      last_=mppi_->solve({p.position.x,p.position.y,tf2::getYaw(p.orientation)},
                         last_,points,limit_,grid);
    } catch(const std::runtime_error& e) { throw nav2_core::NoValidControl(e.what()); }
    geometry_msgs::msg::TwistStamped out;
    out.header.frame_id=map_->getBaseFrameID();
    out.header.stamp=pose.header.stamp;
    out.twist.linear.x=last_.speed;
    out.twist.angular.z=mppi_->rate(last_);
    return out;
  }
};
}  // namespace regression
PLUGINLIB_EXPORT_CLASS(regression::Controller, nav2_core::Controller)
