// grasp_fix: make parallel-gripper grasps hold in Gazebo Classic.
//
// WHY: the arm is position-controlled, and Gazebo moves position-controlled
// joints by teleporting them a tiny step at a time. A teleported finger has
// no velocity, so friction can't drag a held object along: when the arm lifts,
// the fingers slide up the block and leave it behind. (Real grippers don't
// have this problem; it's a simulator limitation.)
//
// WHAT IT DOES: every physics step it looks at the contacts. When BOTH fingers
// have been pressing on the same object for a moment while the gripper is
// closing, it locks that object to the gripper with a joint. As soon as the
// fingers open again, the lock is removed and the object is free (it drops,
// tips over, slides... with normal physics).
//
// The grasp still has to be real: if the fingers miss, or only one touches,
// nothing is attached.
//
// Usage (in the URDF):
//   <gazebo>
//     <plugin name="grasp_fix" filename="libarm_grasp_fix.so">
//       <finger_joint>left_finger_joint</finger_joint>
//       <finger_joint>right_finger_joint</finger_joint>
//       <contact_steps>20</contact_steps>      <!-- steps of two-finger contact before locking -->
//       <release_distance>0.002</release_distance> <!-- metres the fingers must open to release -->
//     </plugin>
//   </gazebo>

#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

namespace arm_gazebo
{

class GraspFix : public gazebo::ModelPlugin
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
          gzerr << "[grasp_fix] no joint named '" << el->Get<std::string>() << "'\n";
          return;
        }
        fingers_.push_back(joint);
      }
    }
    if (fingers_.size() != 2) {
      gzerr << "[grasp_fix] needs exactly two <finger_joint> elements; plugin disabled\n";
      return;
    }
    if (sdf->HasElement("contact_steps")) contact_steps_ = sdf->Get<int>("contact_steps");
    if (sdf->HasElement("release_distance")) release_distance_ = sdf->Get<double>("release_distance");

    // The "palm" is whatever the fingers are mounted on (after Gazebo merged
    // fixed links, that's the last arm link).
    palm_ = fingers_[0]->GetParent();
    // Contacts are only computed when someone asks for them.
    world_->Physics()->GetContactManager()->SetNeverDropContacts(true);

    update_ = gazebo::event::Events::ConnectWorldUpdateEnd(std::bind(&GraspFix::OnUpdate, this));
    gzmsg << "[grasp_fix] watching " << fingers_[0]->GetChild()->GetName() << " + "
          << fingers_[1]->GetChild()->GetName() << " on " << palm_->GetName() << "\n";
  }

private:
  // Which other-model link is each finger touching this step?
  void CollectTouches(std::map<gazebo::physics::LinkPtr, int> & touched_by)
  {
    auto contacts = world_->Physics()->GetContactManager()->GetContacts();
    for (const auto * c : contacts) {
      if (!c || !c->collision1 || !c->collision2) continue;
      auto l1 = c->collision1->GetLink();
      auto l2 = c->collision2->GetLink();
      for (int f = 0; f < 2; ++f) {
        auto finger = fingers_[f]->GetChild();
        gazebo::physics::LinkPtr other;
        if (l1 == finger) other = l2;
        else if (l2 == finger) other = l1;
        if (!other || other->GetModel() == model_ || other->IsStatic()) continue;
        touched_by[other] |= (1 << f);  // bit 0 = left finger, bit 1 = right
      }
    }
  }

  void OnUpdate()
  {
    if (attached_) {
      // Release once the fingers open a little from where they gripped.
      bool opening = true;
      for (int f = 0; f < 2; ++f) {
        opening &= fingers_[f]->Position(0) > grip_pos_[f] + release_distance_;
      }
      if (opening) Detach();
      return;
    }

    std::map<gazebo::physics::LinkPtr, int> touched_by;
    CollectTouches(touched_by);

    gazebo::physics::LinkPtr candidate;
    for (const auto & kv : touched_by) {
      if (kv.second == 0b11) candidate = kv.first;  // both fingers on it
    }
    // Only count while the fingers are (nearly) stopped, i.e. squeezing.
    bool squeezing = std::abs(fingers_[0]->GetVelocity(0)) < 0.02 &&
                     std::abs(fingers_[1]->GetVelocity(0)) < 0.02;
    if (candidate && candidate == candidate_ && squeezing) {
      if (++count_ >= contact_steps_) Attach(candidate);
    } else {
      candidate_ = candidate;
      count_ = 0;
    }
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
    gzmsg << "[grasp_fix] grasped " << object->GetScopedName() << "\n";
  }

  void Detach()
  {
    gzmsg << "[grasp_fix] released " << attached_->GetScopedName() << "\n";
    joint_->Detach();
    joint_->Fini();
    joint_.reset();
    attached_.reset();
    candidate_.reset();
    count_ = 0;
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr palm_;
  std::vector<gazebo::physics::JointPtr> fingers_;
  gazebo::event::ConnectionPtr update_;

  int contact_steps_ = 20;
  double release_distance_ = 0.002;

  gazebo::physics::LinkPtr candidate_;
  int count_ = 0;
  gazebo::physics::LinkPtr attached_;
  gazebo::physics::JointPtr joint_;
  double grip_pos_[2] = {0.0, 0.0};
};

GZ_REGISTER_MODEL_PLUGIN(GraspFix)

}  // namespace arm_gazebo
