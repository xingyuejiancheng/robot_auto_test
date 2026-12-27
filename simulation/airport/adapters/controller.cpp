#include "../algorithms/towing.hpp"
#include <nav2_core/controller.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

namespace regression {
class TowController : public nav2_core::Controller {
  using Observations=geometry_msgs::msg::PoseArray;
  std::vector<Box> fixed_;
  std::vector<Part> parts_;
  std::vector<Pose> route_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Subscription<Observations>::SharedPtr sub_;
  std::mutex mutex_;
  Observations::ConstSharedPtr observed_;
  std::unique_ptr<MPPI> solver_;
  double offset_, main_, max_angle_, limit_, max_speed_, tonnes_, warn_kn_, stop_kn_;
  Control last_{};

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& owner,
                 std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {
    auto node=owner.lock();
    tf_=tf;
    auto get=[&](std::string key) {
      const auto param=name+"."+key;
      if(!node->has_parameter(param))
        node->declare_parameter(param,std::vector<double>{});
      auto vals=node->get_parameter(param).as_double_array();
      for(auto v:vals) if(!std::isfinite(v)) throw std::invalid_argument(param);
      return vals;
    };
    const auto model=get("model"), map=get("boxes"), parts=get("parts");
    if(model.size()!=4 || *std::min_element(model.begin(),model.end())<=0 ||
       map.empty() || map.size()%4 || parts.empty() || parts.size()%4)
      throw std::invalid_argument("Missing tow geometry");
    offset_=model[1]; main_=model[2]; max_angle_=model[3];
    fixed_.clear(); parts_.clear();
    for(size_t i=0;i<map.size();i+=4)
      fixed_.push_back({map[i],map[i+1],map[i+2],map[i+3]});
    for(size_t i=0;i<parts.size();i+=4)
      parts_.push_back({parts[i]!=0.,parts[i+1],parts[i+2],parts[i+3]});
    auto positive=[&](std::string key) {
      const auto param=name+"."+key;
      if(!node->has_parameter(param)) node->declare_parameter(param,0.);
      const double value=node->get_parameter(param).as_double();
      if(!std::isfinite(value) || value<=0.) throw std::invalid_argument(param);
      return value;
    };
    tonnes_=positive("tonnes");
    warn_kn_=positive("load_warn_kn");
    stop_kn_=positive("load_stop_kn");
    if(warn_kn_>=stop_kn_) throw std::invalid_argument("Tow load thresholds");
    limit_=max_speed_=positive("max_speed");
    Config cfg;
    cfg.dt=.2; cfg.horizon=16; cfg.samples=192;
    cfg.wheelbase=model[0]; cfg.max_speed=max_speed_;
    cfg.steering_noise=.042; cfg.temperature=positive("temperature");
    cfg.steering_rate=positive("steering_rate");
    cfg.acceleration=positive("acceleration");
    solver_=std::make_unique<MPPI>(cfg);
    sub_=node->create_subscription<Observations>("airport/obstacles",1,
      [this](Observations::ConstSharedPtr msg){
        std::lock_guard<std::mutex> lock(mutex_); observed_=msg;
      });
  }
  void activate() override { reset(); }
  void deactivate() override { reset(); }
  void cleanup() override { sub_.reset(); solver_.reset(); tf_.reset(); route_.clear(); }
  void reset() override { last_={}; if(solver_) solver_->reset(); }
  void setSpeedLimit(const double &v,const bool &percent) override {
    limit_=v==0?max_speed_:percent?v*max_speed_/100.:v;
  }
  void setPlan(const nav_msgs::msg::Path &path) override {
    if(path.header.frame_id!="odom" || path.poses.empty())
      throw nav2_core::InvalidPath("Tow path must be in odom");
    route_.clear();
    for(const auto& p:path.poses)
      route_.push_back({p.pose.position.x,p.pose.position.y,tf2::getYaw(p.pose.orientation)});
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker*) override {
    if(route_.empty() || pose.header.frame_id!="odom")
      throw nav2_core::InvalidPath("Missing odom route");
    const auto& p=pose.pose;
    Pose start{p.position.x,p.position.y,tf2::getYaw(p.orientation)};
    auto it=std::min_element(route_.begin(),route_.end(),[&](Pose a,Pose b){
      return distance(start,a)<distance(start,b);
    });
    std::vector<Pose> preview(it,it+std::min<long>(15,route_.end()-it));
    auto obstacles=fixed_;
    Observations::ConstSharedPtr observations;
    { std::lock_guard<std::mutex> lock(mutex_); observations=observed_; }
    geometry_msgs::msg::TransformStamped joint;
    try { joint=tf_->lookupTransform("base_link","aircraft",tf2::TimePointZero); }
    catch(const tf2::TransformException &e) {throw nav2_core::ControllerTFError(e.what());}
    const rclcpp::Time stamp(pose.header.stamp);
    if (!observations || observations->header.frame_id!="odom" ||
        std::abs((stamp-rclcpp::Time(observations->header.stamp)).seconds())>.45 ||
        std::abs((stamp-rclcpp::Time(joint.header.stamp)).seconds())>.45)
      throw nav2_core::NoValidControl("Stale tow sensors");
    for(auto& q:observations->poses) obstacles.push_back({q.position.x,q.position.y,.84,.84});
    Towing trailer{start.yaw+tf2::getYaw(joint.transform.rotation),
                   obstacles,parts_,offset_,main_,max_angle_};
    last_.speed=std::max(0.,velocity.linear.x);
    trailer.speed=last_.speed;
    trailer.dt=.2;
    trailer.tonnes=tonnes_;
    trailer.warn_kn=warn_kn_;
    trailer.stop_kn=stop_kn_;
    try {
      last_=solver_->solve(start,last_,preview,limit_,[](double,double){return 0.;},trailer);
    } catch(const std::runtime_error& e) {throw nav2_core::NoValidControl(e.what());}
    geometry_msgs::msg::TwistStamped out;
    out.header=joint.header;
    out.twist.linear.x=last_.speed;
    out.twist.angular.z=solver_->rate(last_);
    return out;
  }
};
}
PLUGINLIB_EXPORT_CLASS(regression::TowController,nav2_core::Controller)
