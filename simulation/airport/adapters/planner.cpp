#include "../algorithms/towing.hpp"
#include <nav2_core/global_planner.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace regression {
// Directed, forward-only apron connectors from the surveyed pickup zone.
// Do not use a point-robot grid planner for a 35 m span.
class ApronPlanner : public nav2_core::GlobalPlanner {
  std::vector<Box> boxes_;
  std::vector<Part> parts_;
  std::vector<double> model_, connectors_;
  rclcpp::Clock::SharedPtr clock_;
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {
    auto node=parent.lock();
    clock_=node->get_clock();
    auto read=[&](std::string field){
      auto key=name+"."+field;
      if(!node->has_parameter(key)) node->declare_parameter(key,std::vector<double>{});
      auto values=node->get_parameter(key).as_double_array();
      for(auto v:values) if(!std::isfinite(v)) throw std::invalid_argument(key);
      return values;
    };
    model_=read("model"); connectors_=read("connectors");
    const auto boxes=read("boxes"), parts=read("parts");
    if(model_.size()!=4 || boxes.empty() || boxes.size()%4 || parts.empty() ||
       parts.size()%4 || connectors_.empty() || connectors_.size()%2)
      throw std::invalid_argument("Invalid apron geometry");
    boxes_.clear(); parts_.clear();
    for(size_t i=0;i<boxes.size();i+=4)
      boxes_.push_back({boxes[i],boxes[i+1],boxes[i+2],boxes[i+3]});
    for(size_t i=0;i<parts.size();i+=4)
      parts_.push_back({parts[i]!=0.,parts[i+1],parts[i+2],parts[i+3]});
  }
  void activate() override {}
  void deactivate() override {}
  void cleanup() override { boxes_.clear(); parts_.clear(); clock_.reset(); }

  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
    const geometry_msgs::msg::PoseStamped& goal,std::function<bool()> cancelled) override {
    nav_msgs::msg::Path path;
    path.header.frame_id="odom"; path.header.stamp=clock_->now();
    const auto& p=start.pose.position;
    const auto& q=goal.pose.position;
    const double yaw=tf2::getYaw(start.pose.orientation);
    if(std::hypot(p.x,p.y)>.25 || std::abs(yaw)>.05 ||
       std::abs(q.x-160.)>.05 || std::abs(std::abs(q.y)-32.)>.05 ||
       std::abs(tf2::getYaw(goal.pose.orientation))>.01) return path;
    for(size_t i=0;i<connectors_.size();i+=2){
      const auto begin=connectors_[i], length=connectors_[i+1];
      if(length<=0) continue;
      Towing train{yaw,boxes_,parts_,model_[1],model_[2],model_[3]};
      train.margin=1.0;  // plus motion bound. Application also verifies 1.5 m by interpolation.
      Pose prev{p.x,p.y,yaw};
      path.poses={start};
      for(int j=1;j<=320;j++){
        if(cancelled()) { path.poses.clear(); return path; }
        const double x=q.x*j/320.;
        const double u=std::clamp((x-begin)/length,0.,1.);
        const double y=q.y*u*u*u*(10-15*u+6*u*u);
        const double a=std::atan(q.y*30*u*u*(1-u)*(1-u)/length);
        Pose next{x,y,a};
        if(!std::isfinite(train.step(prev,next))) break;
        auto v=goal;
        v.header=path.header; v.pose.position.x=x; v.pose.position.y=y;
        v.pose.orientation.z=std::sin(a/2); v.pose.orientation.w=std::cos(a/2);
        path.poses.push_back(v);
        prev=next;
      }
      if(path.poses.size()==321) {
        RCLCPP_INFO(rclcpp::get_logger("apron_planner"),"Validated connector %.1f / %.1f",begin,length);
        return path;
      }
      path.poses.clear();
    }
    return path;
  }
};
}
PLUGINLIB_EXPORT_CLASS(regression::ApronPlanner,nav2_core::GlobalPlanner)
