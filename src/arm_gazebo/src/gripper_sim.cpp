// gripper_sim: the simulated "hardware" of the gripper's fingers.
//
// 1. FLEX SENSORS. Each finger pad has a (simulated) flex / force sensor.
//    Every physics step we add up the contact forces on each finger and
//    publish them on /gripper/flex as [left_N, right_N] (std_msgs/Float64MultiArray,
//    ~100 Hz). A real flex sensor + Arduino would publish the same topic after
//    calibration, so the code that reads it doesn't care which one it talks to.
//
// 2. GRASP FIX. The arm is position-controlled, and Gazebo moves
//    position-controlled joints by teleporting them a tiny step at a time. A
//    teleported finger has no velocity, so friction can't drag a held object
//    along. So when BOTH fingers have pressed on the same object for a moment,
//    we lock it to the gripper with a joint, and unlock it as soon as the
//    fingers open. The grasp still has to be real: if the fingers miss, or only
//    one touches, nothing is attached. The grasped object's name is published on
//    /gripper/grasped ("" when nothing is held).
//
// 3. SLIPPING. Friction can only carry so much: two pads squeezing with
//    F_left + F_right newtons hold at most  grip_friction * (F_left + F_right).
//    If that is less than the object's weight, the object is not locked (or is
//    let go if already held): it slips out. Its name goes out on /gripper/slipped.
//    That makes "how hard do I need to squeeze?" a real question the grip
//    controller can answer by touch.
//
// Usage (in the URDF):
//   <gazebo>
//     <plugin name="gripper_sim" filename="libarm_gripper_sim.so">
//       <finger_joint>left_finger_joint</finger_joint>
//       <finger_joint>right_finger_joint</finger_joint>
//       <contact_steps>20</contact_steps>
//       <release_distance>0.002</release_distance>
//       <grip_friction>1.0</grip_friction>      <!-- pad-to-object friction coefficient -->
//     </plugin>
//   </gazebo>

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

namespace arm_gazebo
{

class GripperSim : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();

    if (sdf->HasElement("finger_joint")) {
      for (auto el = sdf->GetElement("finger_joint"); el; el = el->GetNextElement("finger_joint")) {
        auto joint = model->GetJoint(el->Get<std::string>());
        if (!joint) {
          gzerr << "[gripper_sim] no joint named '" << el->Get<std::string>() << "'\n";
          return;
        }
        fingers_.push_back(joint);
      }
    }
    if (fingers_.size() != 2) {
      gzerr << "[gripper_sim] needs exactly two <finger_joint> elements; plugin disabled\n";
      return;
    }
    if (sdf->HasElement("contact_steps")) contact_steps_ = sdf->Get<int>("contact_steps");
    if (sdf->HasElement("release_distance")) release_distance_ = sdf->Get<double>("release_distance");
    if (sdf->HasElement("grip_friction")) grip_friction_ = sdf->Get<double>("grip_friction");

    // The "palm" is whatever the fingers are mounted on (after Gazebo merged
    // fixed links, that's the last arm link).
    palm_ = fingers_[0]->GetParent();
    // Contacts (and their forces) are only computed when someone asks for them.
    world_->Physics()->GetContactManager()->SetNeverDropContacts(true);

    ros_ = gazebo_ros::Node::Get(sdf);
    flex_pub_ = ros_->create_publisher<std_msgs::msg::Float64MultiArray>("/gripper/flex", 10);
    rclcpp::QoS latched(1);
    latched.transient_local();
    grasp_pub_ = ros_->create_publisher<std_msgs::msg::String>("/gripper/grasped", latched);
    slip_pub_ = ros_->create_publisher<std_msgs::msg::String>("/gripper/slipped", 10);
    PublishGrasped("");

    update_ = gazebo::event::Events::ConnectWorldUpdateEnd(std::bind(&GripperSim::OnUpdate, this));
    gzmsg << "[gripper_sim] flex sensors + grasp fix on " << fingers_[0]->GetChild()->GetName() << " / "
          << fingers_[1]->GetChild()->GetName() << "\n";
  }

private:
  void PublishGrasped(const std::string & name)
  {
    std_msgs::msg::String msg;
    msg.data = name;
    grasp_pub_->publish(msg);
  }

  // One pass over this step's contacts: force on each finger, and which
  // (other-model, non-static) links each finger is touching.
  void ScanContacts(double force[2], std::map<gazebo::physics::LinkPtr, int> & touched_by)
  {
    ignition::math::Vector3d sum[2];
    auto contacts = world_->Physics()->GetContactManager()->GetContacts();
    for (const auto * c : contacts) {
      if (!c || !c->collision1 || !c->collision2) continue;
      auto l1 = c->collision1->GetLink();
      auto l2 = c->collision2->GetLink();
      for (int f = 0; f < 2; ++f) {
        auto finger = fingers_[f]->GetChild();
        bool first = (l1 == finger);
        if (!first && l2 != finger) continue;
        auto other = first ? l2 : l1;
        if (other->GetModel() == model_) continue;  // finger touching its own robot
        for (int k = 0; k < c->count; ++k) {
          sum[f] += first ? c->wrench[k].body1Force : c->wrench[k].body2Force;
        }
        if (!other->IsStatic()) touched_by[other] |= (1 << f);  // bit 0 = left, bit 1 = right
      }
    }
    for (int f = 0; f < 2; ++f) force[f] = sum[f].Length();
  }

  void OnUpdate()
  {
    double force[2];
    std::map<gazebo::physics::LinkPtr, int> touched_by;
    ScanContacts(force, touched_by);

    // ---- flex sensors: average over 10 steps, publish at ~100 Hz
    for (int f = 0; f < 2; ++f) force_acc_[f] += force[f];
    if (++force_n_ >= 10) {
      std_msgs::msg::Float64MultiArray msg;
      msg.data = {force_acc_[0] / force_n_, force_acc_[1] / force_n_};
      flex_pub_->publish(msg);
      force_acc_[0] = force_acc_[1] = 0.0;
      force_n_ = 0;
    }

    // ---- grasp fix
    squeeze_ = 0.95 * squeeze_ + 0.05 * (force[0] + force[1]);  // smoothed total pad force
    if (attached_) {
      bool opening = true;
      for (int f = 0; f < 2; ++f) opening &= fingers_[f]->Position(0) > grip_pos_[f] + release_distance_;
      if (opening) {
        Detach();
        return;
      }
      // too little squeeze for its weight: it slips out
      slip_steps_ = Holds(attached_) ? 0 : slip_steps_ + 1;
      if (slip_steps_ > 40) {
        std_msgs::msg::String msg;
        msg.data = attached_->GetModel()->GetName();
        slip_pub_->publish(msg);
        Detach();
      }
      return;
    }
    gazebo::physics::LinkPtr candidate;
    for (const auto & kv : touched_by) {
      if (kv.second == 0b11) candidate = kv.first;  // both fingers on it
    }
    bool squeezing = std::abs(fingers_[0]->GetVelocity(0)) < 0.02 &&
                     std::abs(fingers_[1]->GetVelocity(0)) < 0.02;
    if (candidate && candidate == candidate_ && squeezing && Holds(candidate)) {
      if (++count_ >= contact_steps_) Attach(candidate);
    } else {
      candidate_ = candidate;
      count_ = 0;
    }
  }

  // Can friction from the current squeeze carry this object's weight?
  bool Holds(const gazebo::physics::LinkPtr & object) const
  {
    double weight = object->GetInertial()->Mass() * 9.81;
    return grip_friction_ * squeeze_ >= weight;
  }

  void Attach(gazebo::physics::LinkPtr object)
  {
    // A revolute joint with both limits at 0 behaves like a weld, and (unlike
    // a "fixed" joint) can be created and removed at runtime with ODE.
    joint_ = world_->Physics()->CreateJoint("revolute", model_);
    joint_->Attach(palm_, object);
    joint_->Load(palm_, object, ignition::math::Pose3d());
    joint_->SetModel(model_);
    joint_->SetUpperLimit(0, 0);
    joint_->SetLowerLimit(0, 0);
    joint_->Init();
    for (int f = 0; f < 2; ++f) grip_pos_[f] = fingers_[f]->Position(0);
    attached_ = object;
    PublishGrasped(object->GetModel()->GetName());
  }

  void Detach()
  {
    joint_->Detach();
    joint_->Fini();
    joint_.reset();
    attached_.reset();
    candidate_.reset();
    count_ = 0;
    slip_steps_ = 0;
    PublishGrasped("");
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr palm_;
  std::vector<gazebo::physics::JointPtr> fingers_;
  gazebo::event::ConnectionPtr update_;

  gazebo_ros::Node::SharedPtr ros_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr flex_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr grasp_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr slip_pub_;
  double grip_friction_ = 1.0;
  double squeeze_ = 0.0;
  int slip_steps_ = 0;
  double force_acc_[2] = {0.0, 0.0};
  int force_n_ = 0;

  int contact_steps_ = 20;
  double release_distance_ = 0.002;
  gazebo::physics::LinkPtr candidate_;
  int count_ = 0;
  gazebo::physics::LinkPtr attached_;
  gazebo::physics::JointPtr joint_;
  double grip_pos_[2] = {0.0, 0.0};
};

GZ_REGISTER_MODEL_PLUGIN(GripperSim)

}  // namespace arm_gazebo
