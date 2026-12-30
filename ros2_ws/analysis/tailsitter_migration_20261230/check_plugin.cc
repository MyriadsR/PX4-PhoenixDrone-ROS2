// Exercise the compiled plugin through its public Gazebo lifecycle, without PX4.
#include <gz/plugin/Loader.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/transport/Node.hh>
#include <sdf/Root.hh>
#include <sdf/Model.hh>
#include <sdf/Plugin.hh>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <thread>

int main(int argc, char **argv) {
  using namespace gz::sim;
  using namespace std::chrono_literals;
  if (argc != 3) return 2;
  sdf::Root root;
  for (const auto &error : root.Load(argv[1])) std::cerr << error << std::endl;
  const auto *model = root.Model();
  if (!model) return 3;
  const auto name = "phoenix::TailsitterAlphaAero";
  gz::plugin::Loader loader;
  loader.LoadLib(argv[2]);
  auto plugin = loader.Instantiate(name);
  if (!plugin) return 4;
  auto *configure = plugin->QueryInterface<ISystemConfigure>();
  auto *update = plugin->QueryInterface<ISystemPreUpdate>();
  if (!configure || !update) return 5;
  EntityComponentManager ecm;
  EventManager events;
  SdfEntityCreator creator(ecm, events);
  Model aircraft(creator.CreateEntities(model));
  for (const auto &p : model->Plugins()) {
    if (p.Name() == name) configure->Configure(aircraft.Entity(), p.Element(), ecm, events);
  }
  auto base = aircraft.LinkByName(ecm, "base_link");
  auto left = aircraft.JointByName(ecm, "left_elevon_joint");
  auto right = aircraft.JointByName(ecm, "right_elevon_joint");
  gz::transport::Node node;
  auto motors = node.Advertise<gz::msgs::Actuators>("/phoenixdrone_alpha/command/motor_speed");
  auto s0 = node.Advertise<gz::msgs::Double>("/model/phoenixdrone_alpha/servo_0");
  auto s1 = node.Advertise<gz::msgs::Double>("/model/phoenixdrone_alpha/servo_1");
  for (int i=0; !motors.HasConnections() || !s0.HasConnections() || !s1.HasConnections(); ++i) {
    if (i>100) return 6;
    std::this_thread::sleep_for(10ms);
  }
  ecm.SetComponentData<components::WorldPose>(base, gz::math::Pose3d::Zero);
  ecm.SetComponentData<components::WorldAngularVelocity>(base,gz::math::Vector3d::Zero);
  UpdateInfo info;
  info.paused=false;
  info.dt=2ms;
  std::cout << std::setprecision(17);
  double l,r,fl,fr,x,y,z;
  for (int i=0; std::cin>>x>>y>>z>>l>>r>>fl>>fr; ++i) {
    // Step changes every 50 simulation steps, random air velocity on every step.
    if (i%50==0) {
      gz::msgs::Actuators rotor;
      rotor.add_velocity(l);
      rotor.add_velocity(r);
      motors.Publish(rotor);
      gz::msgs::Double flap;
      flap.set_data(fr);
      s0.Publish(flap);
      flap.set_data(fl);
      s1.Publish(flap);
      std::this_thread::sleep_for(10ms);
    }
    info.iterations=i+1;
    info.simTime+=info.dt;
    ecm.SetComponentData<components::WorldLinearVelocity>(base,gz::math::Vector3d(z,-y,x));
    if (auto *w = ecm.Component<components::ExternalWorldWrenchCmd>(base)) w->Data().Clear();
    update->PreUpdate(info, ecm);
    const auto *w = ecm.Component<components::ExternalWorldWrenchCmd>(base);
    const auto *a = ecm.Component<components::JointPositionReset>(left);
    const auto *b = ecm.Component<components::JointPositionReset>(right);
    if (!w || !a || !b) return 7;
    const auto &f=w->Data().force(), &m=w->Data().torque();
    std::cout << f.z() << ' ' << -f.y() << ' ' << f.x() << ' '
              << m.z() << ' ' << -m.y() << ' ' << m.x() << ' '
              << a->Data().at(0) << ' ' << b->Data().at(0) << '\n';
  }
  return 0;
}
