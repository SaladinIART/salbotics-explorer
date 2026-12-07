// Explorer 6 wheel motor current in Gazebo (CP-V14, owner grill 2026-12-08).
//
// The brain's Kerb gate counts a front wheel pushing over 2.5 A as the touch of the kerb (rover_setups.h kKerbTouchA).
// Gazebo reports no joint effort for velocity-controlled joints, so this system reads the torque each wheel joint
// transmits (the motor's torque on the wheel) and turns it into amps: 1.40 N.m at the wheel is the MDD3A's 3 A limit
// (Calculated, sim/e6_model.py WHEEL_NM), so I = |torque| x 3 / 1.40. No-load current is left out (Assumption: small
// against 2.5 A). Low-passed over 0.1 s (Assumption): the drive board's current is a model from its PI loop's smooth
// volts (drive_core.h), while Gazebo's stiff speed control chatters 0-3 A at a steady 0.15 m/s; unfiltered, that
// chatter disarmed the Kerb gate on every start (CP-V14 test). Published every 20 ms of sim time on
// e6/<wheel>/current (gz.msgs.Double, amps).
// PLC view: a current transducer on each motor lead, scaled from the drive's rating plate.
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/transport/Node.hh>

namespace e6 {
using namespace gz::sim;

class WheelCurrent : public System, public ISystemConfigure, public ISystemPostUpdate {
 public:
  void Configure(const Entity& entity, const std::shared_ptr<const sdf::Element>& sdf, EntityComponentManager& ecm,
                 EventManager&) override {
    Model model(entity);
    amps_per_nm_ = sdf->Get<double>("amps_per_nm", amps_per_nm_).first;
    tau_s_ = sdf->Get<double>("filter_s", tau_s_).first;
    for (auto e = sdf->FindElement("wheel"); e; e = e->GetNextElement("wheel")) {
      const std::string name = e->Get<std::string>();
      Wheel w;
      w.joint = model.JointByName(ecm, name + "_joint");
      if (w.joint == kNullEntity) continue;
      if (!ecm.Component<components::JointTransmittedWrench>(w.joint))
        ecm.CreateComponent(w.joint, components::JointTransmittedWrench());
      w.pub = node_.Advertise<gz::msgs::Double>("e6/" + name + "/current");
      wheels_.push_back(std::move(w));
    }
  }

  void PostUpdate(const UpdateInfo& info, const EntityComponentManager& ecm) override {
    if (info.paused) return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double k = dt / (tau_s_ + dt);
    for (auto& w : wheels_) {
      const auto* wr = ecm.Component<components::JointTransmittedWrench>(w.joint);
      const auto* ax = ecm.Component<components::JointAxis>(w.joint);
      if (!wr || !ax) continue;
      const gz::math::Vector3d tq = gz::msgs::Convert(wr->Data().torque());
      const gz::math::Vector3d a = ax->Data().Xyz().Normalized();
      w.amps += k * (std::fabs(tq.Dot(a)) * amps_per_nm_ - w.amps);
    }
    if (t - last_s_ < 0.020) return;
    last_s_ = t;
    for (auto& w : wheels_) {
      gz::msgs::Double m;
      m.set_data(w.amps);
      w.pub.Publish(m);
    }
  }

 private:
  struct Wheel {
    Entity joint = kNullEntity;
    double amps = 0.0;
    gz::transport::Node::Publisher pub;
  };
  gz::transport::Node node_;
  std::vector<Wheel> wheels_;
  double amps_per_nm_ = 3.0 / 1.40;   // Calculated: the MDD3A's 3 A limit at 1.40 N.m (sim/e6_model.py WHEEL_NM)
  double tau_s_ = 0.1;                // Assumption: the board's current model follows its smooth PI volts
  double last_s_ = -1.0;
};
}  // namespace e6

GZ_ADD_PLUGIN(e6::WheelCurrent, gz::sim::System, e6::WheelCurrent::ISystemConfigure,
              e6::WheelCurrent::ISystemPostUpdate)
