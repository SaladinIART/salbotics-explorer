// Explorer 6's differential bar in Gazebo (CP-V13, owner grill 2026-12-07).
//
// On the robot a bar across the body ties the two rockers: when one rocker pitches up, the other pitches down by the
// same angle (rocker_R = -rocker_L), and the body sits at the average. Gazebo's default engine (DART) ignores the
// URDF's <mimic>, and neither engine accepts a closed loop of links, so the bar is modelled as a stiff torsion spring:
// every physics step (1 ms) the two rockers get equal torques  tau = -k (qL + qR) - c (wL + wR).  The torques are
// internal (the bar pushes on both rockers, the body takes the reaction through the pivots), as the real bar does.
// The torques go on the links (rocker +tau, body -tau about the rocker axis), not as joint force commands: a joint
// force command on the rockers stopped DART driving the coaxial knee joints (CP-V13 test).
// PLC view: a fast interlock task that keeps two axes geared together, run inside the physics scan, not the 20 ms one.
#include <optional>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace e6 {
using namespace gz::sim;

class DifferentialBar : public System, public ISystemConfigure, public ISystemPreUpdate {
 public:
  void Configure(const Entity& entity, const std::shared_ptr<const sdf::Element>& sdf, EntityComponentManager& ecm,
                 EventManager&) override {
    Model model(entity);
    left_ = Joint(model.JointByName(ecm, sdf->Get<std::string>("left_joint", "rocker_L_joint").first));
    right_ = Joint(model.JointByName(ecm, sdf->Get<std::string>("right_joint", "rocker_R_joint").first));
    body_ = Link(model.LinkByName(ecm, sdf->Get<std::string>("body_link", "body").first));
    rocker_l_ = Link(model.LinkByName(ecm, sdf->Get<std::string>("left_link", "rocker_L").first));
    rocker_r_ = Link(model.LinkByName(ecm, sdf->Get<std::string>("right_link", "rocker_R").first));
    body_.EnableVelocityChecks(ecm, true);
    k_ = sdf->Get<double>("stiffness", k_).first;
    c_ = sdf->Get<double>("damping", c_).first;
    for (Joint* j : {&left_, &right_}) {
      j->EnablePositionCheck(ecm, true);
      j->EnableVelocityCheck(ecm, true);
    }
    gzmsg << "e6 differential bar: rockers " << (left_.Valid(ecm) ? "found" : "MISSING") << " / "
          << (right_.Valid(ecm) ? "found" : "MISSING") << ", links "
          << (body_.Valid(ecm) && rocker_l_.Valid(ecm) && rocker_r_.Valid(ecm) ? "found" : "MISSING") << ", k " << k_
          << " N.m/rad, c " << c_ << " N.m.s/rad" << std::endl;
  }

  void PreUpdate(const UpdateInfo& info, EntityComponentManager& ecm) override {
    if (info.paused) return;
    const auto ql = left_.Position(ecm), qr = right_.Position(ecm);
    const auto wl = left_.Velocity(ecm), wr = right_.Velocity(ecm);
    if (!ql || !qr || !wl || !wr || ql->empty() || qr->empty() || wl->empty() || wr->empty()) return;
    const double tau = -k_ * ((*ql)[0] + (*qr)[0]) - c_ * ((*wl)[0] + (*wr)[0]);
    const auto pose = body_.WorldPose(ecm);
    if (!pose) return;
    const gz::math::Vector3d axis = pose->Rot().RotateVector(gz::math::Vector3d::UnitY);   // the rockers' axis (0 1 0)
    const gz::math::Vector3d zero = gz::math::Vector3d::Zero, t = tau * axis;
    rocker_l_.AddWorldWrench(ecm, zero, t);
    rocker_r_.AddWorldWrench(ecm, zero, t);
    body_.AddWorldWrench(ecm, zero, -2.0 * t);
  }

 private:
  Joint left_{kNullEntity}, right_{kNullEntity};
  Link body_{kNullEntity}, rocker_l_{kNullEntity}, rocker_r_{kNullEntity};
  double k_ = 2000.0;   // Design: N.m/rad, keeps qL + qR under 0.5 deg at about 15 N.m across the bar
  double c_ = 2.0;      // Design: N.m.s/rad; explicit torques need c dt / I under 2 (rocker I about 0.005 kg.m2)
};
}  // namespace e6

GZ_ADD_PLUGIN(e6::DifferentialBar, gz::sim::System, e6::DifferentialBar::ISystemConfigure,
              e6::DifferentialBar::ISystemPreUpdate)
