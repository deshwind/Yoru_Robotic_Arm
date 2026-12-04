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
//    If that is less than the load on the object (its weight, plus anyone
//    pulling on it), the object is not locked (or is let go if already held):
//    it slips out. Its name goes out on /gripper/slipped. That's also how a
//    hand-over works: pull on a held object and it slides out of the fingers.
//    That makes "how hard do I need to squeeze?" a real question the grip
//    controller can answer by touch.
//    /gripper/pull [fx, fy, fz, seconds] pushes on the held object (world
//    frame) for a while: the simulator's stand-in for a person taking it.
//    /gripper/load reports [load_N, grip_N] ~100 times a second.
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
#include <mutex>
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
    // [load_N, grip_N]: what the held object pulls with vs what friction can hold
    load_pub_ = ros_->create_publisher<std_msgs::msg::Float64MultiArray>("/gripper/load", 10);
    pull_sub_ = ros_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/gripper/pull", 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 4) return;
        std::lock_guard<std::mutex> lock(pull_mutex_);
        pull_ = ignition::math::Vector3d(msg->data[0], msg->data[1], msg->data[2]);
        pull_seconds_ = msg->data[3];
      });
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
        if (!other || !other->GetModel()) continue;  // an object being deleted (scene editor)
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
      std_msgs::msg::Float64MultiArray load;
      load.data = {attached_ ? load_ : 0.0, grip_friction_ * squeeze_};
      load_pub_->publish(load);
      force_acc_[0] = force_acc_[1] = 0.0;
      force_n_ = 0;
    }

    // ---- grasp fix
    squeeze_ = 0.95 * squeeze_ + 0.05 * (force[0] + force[1]);  // smoothed total pad force
    if (attached_) {
      bool opening = true;
      for (int f = 0; f < 2; ++f) opening &= fingers_[f]->Position(0) > grip_pos_[f] + release_distance_;
      // nothing touching it any more (neither finger, for 50 ms): it isn't held. This also frees
      // an object that was teleported into open fingers (and locked with the fingers wide open)
      untouched_steps_ = touched_by.count(attached_) ? 0 : untouched_steps_ + 1;
      if (opening || untouched_steps_ > 50) {
        Detach();
        return;
      }
      ApplyPull();
      // Load the weld carries (weight + pulls), smoothed over ~50 ms so the jolts
      // of normal arm motion don't count. Too little squeeze for it: it slips out.
      double now_load = joint_->GetForceTorque(0u).body2Force.Length();
      if (std::isfinite(now_load)) load_ = 0.98 * load_ + 0.02 * now_load;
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

  // A pending /gripper/pull: push on the held object until its time is up
  void ApplyPull()
  {
    double now = world_->SimTime().Double();
    {
      std::lock_guard<std::mutex> lock(pull_mutex_);
      if (pull_seconds_ > 0) {
        pull_force_ = pull_;
        pull_until_ = now + pull_seconds_;
        pull_seconds_ = 0;
      }
    }
    if (now < pull_until_) attached_->AddForce(pull_force_);
  }

  // Can friction from the current squeeze carry this object's weight?
  bool Holds(const gazebo::physics::LinkPtr & object) const
  {
    double weight = object->GetInertial()->Mass() * 9.81;
    double load = (object == attached_) ? std::max(weight, load_) : weight;
    return grip_friction_ * squeeze_ >= load;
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
    joint_->SetProvideFeedback(true);  // so we can feel the load it carries
    load_ = object->GetInertial()->Mass() * 9.81;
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
    untouched_steps_ = 0;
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
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr load_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pull_sub_;
  std::mutex pull_mutex_;
  ignition::math::Vector3d pull_, pull_force_;
  double pull_seconds_ = 0.0, pull_until_ = 0.0;
  double grip_friction_ = 1.0;
  double squeeze_ = 0.0;
  double load_ = 0.0;
  int slip_steps_ = 0;
  int untouched_steps_ = 0;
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
