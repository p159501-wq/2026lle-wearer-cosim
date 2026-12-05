#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Component.hh>
#include <ignition/gazebo/components/Factory.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/RegisterMore.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include "WearerTrial.hh"

namespace ignition::gazebo {
inline namespace IGNITION_GAZEBO_VERSION_NAMESPACE {
namespace components {
using WearerRecordUntil = Component<double, class WearerRecordUntilTag>;
IGN_GAZEBO_REGISTER_COMPONENT("lle_walk.WearerRecordUntil", WearerRecordUntil)
}
}
}

namespace lle_walk
{
namespace sim = ignition::gazebo;
namespace comp = ignition::gazebo::components;
namespace math = ignition::math;
constexpr double missing = std::numeric_limits<double>::quiet_NaN();

void setRecordUntil(sim::EntityComponentManager &ecm, sim::Entity model, double endSimTime)
{
  ecm.SetComponentData<comp::WearerRecordUntil>(model, endSimTime);
}

class WearerAudit : public sim::System, public sim::ISystemConfigure,
                    public sim::ISystemPostUpdate
{
  struct Foot
  {
    sim::Entity collision = sim::kNullEntity;
    math::Vector3d size;
    math::Pose3d previousPose;
    bool lastOnGround = false;
  };

  struct Body
  {
    sim::Entity link;
    double mass;
    math::Vector3d center;
  };

  public: void Configure(const sim::Entity &entity,
      const std::shared_ptr<const sdf::Element> &,
      sim::EntityComponentManager &, sim::EventManager &) override
  {
    model = entity;
    const char *path = std::getenv("LLE_WALK_CSV");
    if (!path || !*path)
      return;
    // Match the controller's 1.5 s settling phase and allow 2.5 s after
    // walking stops. Keeping the desktop open then consumes no disk space.
    if (const char *configured = std::getenv("LLE_WALK_DURATION"))
    {
      char *end = nullptr;
      const double duration = std::strtod(configured, &end);
      if (end != configured && *end == '\0' && std::isfinite(duration) &&
          duration >= 4.0 && duration <= 3600.0)
        recordSeconds = 1.5 + duration + 2.5;
    }
    csv.open(path);
    if (!csv)
    {
      std::cerr << "WearerAudit could not open " << path << '\n';
      return;
    }
    csv << "sim_s,pelvis_x_m,pelvis_y_m,pelvis_z_m,torso_tilt_rad,total_mass_kg,com_z_m";
    for (const auto &side : {"right", "left"})
      for (const auto &field : {"contact", "contact_points", "sole_x_m",
          "sole_y_m", "sole_lowest_z_m", "contact_slip_m_s"})
        csv << ',' << side << '_' << field;
    csv << '\n' << std::setprecision(10);
    csv.flush();
  }

  private: bool Resolve(const sim::EntityComponentManager &ecm)
  {
    sim::Model robot(model);
    base = robot.LinkByName(ecm, "base_link");
    const auto plane = ecm.EntityByComponents(comp::Model(), comp::Name("ground_plane"));
    const auto planeLink = sim::Model(plane).LinkByName(ecm, "link");
    auto planes = ecm.ChildrenByComponents(planeLink, comp::Collision(),
        comp::Name("ground_collision"));
    if (planes.empty() || base == sim::kNullEntity)
      return false;
    ground = planes.front();
    for (int i = 0; i < 2; ++i)
    {
      const auto link = robot.LinkByName(ecm, i == 0 ? "right_foot" : "left_foot");
      auto soles = ecm.ChildrenByComponents(link, comp::Collision(),
          comp::Name(i == 0 ? "sole_r" : "sole_l"));
      if (soles.empty())
        return false;
      auto geometry = ecm.Component<comp::Geometry>(soles.front());
      if (!geometry || !geometry->Data().BoxShape() ||
          !ecm.Component<comp::ContactSensorData>(soles.front()))
        return false;
      feet[i].collision = soles.front();
      feet[i].size = geometry->Data().BoxShape()->Size();
    }
    bodies.clear();
    totalMass = 0;
    for (auto id : ecm.ChildrenByComponents(model, comp::Link()))
    {
      auto inertial = ecm.Component<comp::Inertial>(id);
      if (!inertial)
        continue;
      const auto &properties = inertial->Data();
      const double mass = properties.MassMatrix().Mass();
      bodies.push_back({id, mass, properties.Pose().Pos()});
      totalMass += mass;
    }
    return totalMass > 0;
  }

  private: void WriteFoot(Foot &foot, const sim::EntityComponentManager &ecm, double dt)
  {
    const auto pose = sim::worldPose(foot.collision, ecm);
    const auto half = foot.size * 0.5;
    double lowest = std::numeric_limits<double>::infinity();
    for (double x : {-half.X(), half.X()})
      for (double y : {-half.Y(), half.Y()})
        for (double z : {-half.Z(), half.Z()})
          lowest = std::min(lowest,
              (pose.Pos() + pose.Rot().RotateVector(math::Vector3d(x,y,z))).Z());
    const auto sole = pose.Pos() + pose.Rot().RotateVector(math::Vector3d(0,0,-half.Z()));
    const auto data = ecm.Component<comp::ContactSensorData>(foot.collision);
    int points = 0;
    double slipSum = 0;
    // Collision IDs remain available even when Fortress disables collision names.
    for (const auto &contact : data->Data().contact())
    {
      const bool floorPair =
        (contact.collision1().id() == foot.collision && contact.collision2().id() == ground) ||
        (contact.collision2().id() == foot.collision && contact.collision1().id() == ground);
      if (!floorPair)
        continue;
      for (const auto &position : contact.position())
      {
        ++points;
        if (!foot.lastOnGround || dt <= 0)
          continue;
        // Locate this same material point on the previous rigid shoe. Changes
        // in the contact patch during heel/toe rotation do not count as slip.
        const math::Vector3d now(position.x(), position.y(), position.z());
        const auto local = pose.Rot().RotateVectorReverse(now - pose.Pos());
        const auto before = foot.previousPose.Pos() + foot.previousPose.Rot().RotateVector(local);
        slipSum += std::hypot(now.X()-before.X(), now.Y()-before.Y()) / dt;
      }
    }
    const double slip = foot.lastOnGround && points && dt > 0 ? slipSum / points : missing;
    csv << ',' << (points > 0) << ',' << points << ',' << sole.X() << ',' << sole.Y()
        << ',' << lowest << ',' << slip;
    foot.previousPose = pose;
    foot.lastOnGround = points > 0;
  }

  public: void PostUpdate(const sim::UpdateInfo &info,
      const sim::EntityComponentManager &ecm) override
  {
    if (!csv.is_open() || info.paused)
      return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (t + 1e-9 < next)
      return;
    if (!ready && !(ready = Resolve(ecm)))
      return;
    if (!rows)
      firstSample = t;
    const auto deadline = ecm.Component<comp::WearerRecordUntil>(model);
    if (t > (deadline ? deadline->Data() : firstSample + recordSeconds))
    {
      if (!idle)
        csv.flush();
      idle = true;
      return;
    }
    if (idle)
    {
      for (auto &foot : feet)
        foot.lastOnGround = false;
      idle = false;
    }
    const auto rootPose = sim::worldPose(base, ecm);
    // Midpoint between the original exoskeleton hip axes, in base_link.
    const auto pelvis = rootPose.Pos() + rootPose.Rot().RotateVector(math::Vector3d(0,0,0.885));
    const auto up = rootPose.Rot().RotateVector(math::Vector3d(0,0,1));
    double weightedHeight = 0;
    for (const auto &body : bodies)
    {
      const auto pose = sim::worldPose(body.link, ecm);
      weightedHeight += body.mass * (pose.Pos() + pose.Rot().RotateVector(body.center)).Z();
    }
    csv << t << ',' << pelvis.X() << ',' << pelvis.Y() << ',' << pelvis.Z() << ','
        << std::acos(std::clamp(up.Z(), -1.0, 1.0)) << ',' << totalMass << ',' << weightedHeight / totalMass;
    for (auto &foot : feet)
      WriteFoot(foot, ecm, t - previous);
    csv << '\n';
    if (++rows % 10 == 0)
      csv.flush();
    next = (std::floor((t + 1e-9) * 100) + 1) / 100;
    previous = t;
  }
  private: sim::Entity model = sim::kNullEntity, base = sim::kNullEntity, ground = sim::kNullEntity;
  private: std::array<Foot, 2> feet;
  private: std::vector<Body> bodies;
  private: double totalMass = 0;
  private: std::ofstream csv;
  private: double previous = 0, next = 0;
  private: double firstSample = 0, recordSeconds = 22.0;
  private: bool ready = false, idle = false;
  private: unsigned rows = 0;
};
}
IGNITION_ADD_PLUGIN(lle_walk::WearerAudit, ignition::gazebo::System,
                    lle_walk::WearerAudit::ISystemConfigure,
                    lle_walk::WearerAudit::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(lle_walk::WearerAudit, "lle_walk::WearerAudit")
