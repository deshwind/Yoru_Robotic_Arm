// fragile: makes an object "break" if the gripper squeezes it too hard.
//
// Gazebo objects are rigid, so nothing really shatters. Instead, every physics
// step this plugin adds up the force the robot's fingers press on the object.
// If that stays above <break_force> for a few steps, the object is BROKEN:
//   - it turns a cracked colour in the Gazebo window
//   - its name is published on /objects/broken (std_msgs/String)
// Publishing anything on /objects/reset (std_msgs/Empty) mends it again.
//
// Usage (on an object model in the world file):
//   <plugin name="fragile_glass" filename="libarm_fragile.so">
//     <break_force>6.0</break_force>          <!-- newtons -->
//     <robot_model>learn_arm</robot_model>    <!-- whose fingers count -->
//     <broken_color>0.35 0.3 0.3 1</broken_color>
//   </plugin>

#include <algorithm>
#include <functional>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

namespace arm_gazebo
{

class Fragile : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    link_ = model->GetLink();
    if (sdf->HasElement("break_force")) break_force_ = sdf->Get<double>("break_force");
    if (sdf->HasElement("robot_model")) robot_ = sdf->Get<std::string>("robot_model");
    if (sdf->HasElement("broken_color")) broken_color_ = sdf->Get<ignition::math::Color>("broken_color");

    // Remember the visual's name and colours so it can be restored.
    auto vis = link_->GetSDF()->HasElement("visual") ? link_->GetSDF()->GetElement("visual") : nullptr;
    if (vis) {
      visual_name_ = link_->GetScopedName() + "::" + vis->Get<std::string>("name");
      if (vis->HasElement("material")) {
        auto mat = vis->GetElement("material");
        if (mat->HasElement("ambient")) ambient_ = mat->Get<ignition::math::Color>("ambient");
        if (mat->HasElement("diffuse")) diffuse_ = mat->Get<ignition::math::Color>("diffuse");
      }
    }

    world_->Physics()->GetContactManager()->SetNeverDropContacts(true);
    gz_ = gazebo::transport::NodePtr(new gazebo::transport::Node());
    gz_->Init(world_->Name());
    visual_pub_ = gz_->Advertise<gazebo::msgs::Visual>("~/visual");

    ros_ = gazebo_ros::Node::Get(sdf);
    broken_pub_ = ros_->create_publisher<std_msgs::msg::String>("/objects/broken", 10);
    reset_sub_ = ros_->create_subscription<std_msgs::msg::Empty>(
      "/objects/reset", 10, [this](std_msgs::msg::Empty::SharedPtr) { reset_requested_ = true; });

    update_ = gazebo::event::Events::ConnectWorldUpdateEnd(std::bind(&Fragile::OnUpdate, this));
  }

private:
  void SetColor(const ignition::math::Color & ambient, const ignition::math::Color & diffuse)
  {
    if (visual_name_.empty()) return;
    gazebo::msgs::Visual msg;
    msg.set_name(visual_name_);
    msg.set_parent_name(link_->GetScopedName());
    auto * mat = msg.mutable_material();
    gazebo::msgs::Set(mat->mutable_ambient(), ambient);
    gazebo::msgs::Set(mat->mutable_diffuse(), diffuse);
    visual_pub_->Publish(msg);
  }

  void OnUpdate()
  {
    if (reset_requested_) {
      reset_requested_ = false;
      if (broken_) {
        broken_ = false;
        SetColor(ambient_, diffuse_);
      }
      over_ = 0;
    }
    if (broken_) return;

    // Biggest force any single robot link (finger) presses on us this step
    ignition::math::Vector3d per_link[8];
    gazebo::physics::LinkPtr links[8];
    int n = 0;
    for (const auto * c : world_->Physics()->GetContactManager()->GetContacts()) {
      if (!c || !c->collision1 || !c->collision2) continue;
      auto l1 = c->collision1->GetLink(), l2 = c->collision2->GetLink();
      bool we_are_1 = (l1 == link_);
      if (!we_are_1 && l2 != link_) continue;
      auto other = we_are_1 ? l2 : l1;
      if (!other || !other->GetModel()) continue;  // an object being deleted (scene editor)
      if (other->GetModel()->GetName() != robot_) continue;
      int i = 0;
      while (i < n && links[i] != other) ++i;
      if (i == n) {
        if (n == 8) continue;
        links[n++] = other;
      }
      for (int k = 0; k < c->count; ++k) {
        per_link[i] += we_are_1 ? c->wrench[k].body1Force : c->wrench[k].body2Force;
      }
    }
    double squeeze = 0.0;
    for (int i = 0; i < n; ++i) squeeze = std::max(squeeze, per_link[i].Length());

    over_ = squeeze > break_force_ ? over_ + 1 : 0;
    if (over_ >= 15) {  // 15 ms above the limit
      broken_ = true;
      SetColor(broken_color_, broken_color_);
      std_msgs::msg::String msg;
      msg.data = model_->GetName();
      broken_pub_->publish(msg);
      gzmsg << "[fragile] " << model_->GetName() << " broke (" << squeeze << " N > " << break_force_ << " N)\n";
    }
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr link_;
  gazebo::event::ConnectionPtr update_;
  gazebo::transport::NodePtr gz_;
  gazebo::transport::PublisherPtr visual_pub_;
  gazebo_ros::Node::SharedPtr ros_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr broken_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;

  double break_force_ = 5.0;
  std::string robot_ = "learn_arm";
  ignition::math::Color broken_color_{0.35, 0.3, 0.3, 1.0};
  ignition::math::Color ambient_{0.5, 0.5, 0.5, 1.0}, diffuse_{0.8, 0.8, 0.8, 1.0};
  std::string visual_name_;
  bool broken_ = false;
  bool reset_requested_ = false;
  int over_ = 0;
};

GZ_REGISTER_MODEL_PLUGIN(Fragile)

}  // namespace arm_gazebo
