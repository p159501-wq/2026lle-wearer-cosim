#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/JointForceCmd.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include "WearerTrial.hh"

namespace lle_walk {
namespace sim = ignition::gazebo;
namespace comp = sim::components;
using Vec = ignition::math::Vector3d;
using Six = std::array<double, 6>;
using JointMsg = sensor_msgs::msg::JointState;
using PoseMsg = geometry_msgs::msg::PoseStamped;
using WrenchMsg = geometry_msgs::msg::WrenchStamped;
using TrajectoryMsg = trajectory_msgs::msg::JointTrajectory;
using TextMsg = std_msgs::msg::String;
using ECM = sim::EntityComponentManager;

constexpr double pi = 3.141592653589793;
constexpr double bodyWeight = (65.0 + 1.729185130329681) * 9.81;
constexpr double duty = 0.60;
constexpr double startAt = 1.5;
constexpr double ramp = 1.6;
constexpr double ankleHeight = 0.102;
const std::array<std::string, 6> names = {
    "j_hip_r", "j_knee_r", "j_foot_r", "j_hip_l", "j_knee_l", "j_foot_l"};
const std::array<std::string, 2> shoulderNames = {"j_shoulder_r","j_shoulder_l"};

sim::Entity actuatedJoint(sim::Model &model, ECM &ecm, const std::string &name) {
  const auto joint = model.JointByName(ecm,name);
  if (joint == sim::kNullEntity) throw std::runtime_error("Missing walking joint " + name);
  if (!ecm.Component<comp::JointPosition>(joint))
    ecm.CreateComponent(joint, comp::JointPosition());
  if (!ecm.Component<comp::JointVelocity>(joint))
    ecm.CreateComponent(joint, comp::JointVelocity());
  ecm.CreateComponent(joint, comp::JointForceCmd({0.0}));
  return joint;
}

double parameter(const char *name, double fallback, double low, double high) {
  const char *raw = std::getenv(name);
  if (!raw || !*raw) return fallback;
  char *end = nullptr;
  const double value = std::strtod(raw, &end);
  if (*end != '\0' || !std::isfinite(value) || value < low || value > high)
    throw std::runtime_error(std::string("Invalid walking parameter ") + name);
  return value;
}

double smooth(double x) {
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

// Cumulative integral of the cubic velocity ramp; gives a continuous target path.
double rampIntegral(double t) {
  if (t <= 0) return 0;
  if (t >= ramp) return t - 0.5 * ramp;
  const double x = t / ramp;
  return ramp * (x*x*x - 0.5*x*x*x*x);
}

struct Step {
  double y, lift, weight;
};

Step stepAt(double phase, double stride, double clearance) {
  phase -= std::floor(phase);
  if (phase < duty) {
    const double load = smooth(phase / 0.07) * smooth((duty - phase) / 0.07);
    return {stride*(0.5*duty - phase), 0., load};
  }
  const double u = (phase-duty)/(1.-duty);
  const double s = std::sin(pi*u);
  return {stride*(0.5*duty-phase + smooth(u)), clearance*s*s, 0.};
}

// One period of absolute mechanical joint targets, in model order and radians.
struct Keyframe {
  double time;
  Six position;
};

std::string readCycle(const TrajectoryMsg &msg, double period, std::vector<Keyframe> &out) {
  if (msg.points.empty() && msg.joint_names.empty()) return {};  // Native gait.
  if (msg.joint_names.size() != names.size()) return "expected six named joints";
  std::array<std::size_t, 6> order{};
  for (std::size_t i=0; i<names.size(); ++i) {
    const auto found = std::find(msg.joint_names.begin(),msg.joint_names.end(),names[i]);
    if (found == msg.joint_names.end()) return "missing joint " + names[i];
    order[i] = static_cast<std::size_t>(found-msg.joint_names.begin());
  }
  if (msg.points.size()<3 || msg.points.size()>257) return "expected 3 to 257 cycle points";
  for (const auto &point : msg.points) {
    if (point.positions.size()!=6 || !point.velocities.empty() ||
        !point.accelerations.empty() || !point.effort.empty())
      return "each point must have only six positions";
    const auto &d = point.time_from_start;
    if (d.sec<0 || d.nanosec>=1000000000u) return "invalid point time";
    Keyframe k{d.sec + d.nanosec*1.e-9, {}};
    if (out.empty() ? k.time!=0. : k.time<=out.back().time)
      return "point times must start at zero and strictly increase";
    for (std::size_t i=0; i<6; ++i) {
      const double limit = i%3==2 ? 1. : 2.5;
      k.position[i] = point.positions[order[i]];
      if (!std::isfinite(k.position[i]) || std::abs(k.position[i])>limit)
        return "position outside mechanical limits for " + names[i];
      if (!out.empty() && std::abs(k.position[i]-out.back().position[i]) >
          8.*(k.time-out.back().time)+1.e-9)
        return "segment exceeds 8 rad/s for " + names[i];
    }
    out.push_back(k);
  }
  if (std::abs(out.back().time-period)>1.e-6) return "last point must equal the model period";
  for (std::size_t i=0; i<6; ++i)
    if (std::abs(out.back().position[i]-out.front().position[i])>1.e-6)
      return "last point must repeat the first position";
  out.back().time = period;
  out.back().position = out.front().position;
  return {};
}

Six sampleCycle(const std::vector<Keyframe> &cycle, double phase, double period) {
  const double at = (phase-std::floor(phase))*period;
  const auto high = std::lower_bound(cycle.begin()+1,cycle.end(),at,
      [](const Keyframe &point,double time) {return point.time<time;});
  const auto &low = *(high-1);
  const double u = (at-low.time)/(high->time-low.time);
  Six target{};
  for (std::size_t i=0; i<6; ++i)
    target[i] = low.position[i]+u*(high->position[i]-low.position[i]);
  return target;
}

class WearerWalk : public sim::System, public sim::ISystemConfigure,
                   public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 ECM &ecm, sim::EventManager &) override {
    modelEntity = entity;
    sim::Model model(entity);
    base = sim::Link(model.LinkByName(ecm, "base_link"));
    if (!base.Valid(ecm)) throw std::runtime_error("Missing free base_link");
    base.EnableVelocityChecks(ecm);
    if (!ecm.Component<comp::WorldPose>(base.Entity()))
      ecm.CreateComponent(base.Entity(), comp::WorldPose());
    for (std::size_t i = 0; i < names.size(); ++i)
      joints[i] = actuatedJoint(model,ecm,names[i]);
    for (std::size_t i=0; i<2; ++i) {
      shoulders[i] = actuatedJoint(model,ecm,shoulderNames[i]);
      const auto arm = model.LinkByName(ecm,i == 0 ? "shoulder_r" : "shoulder_l");
      const auto *inertia = ecm.Component<comp::Inertial>(arm);
      if (!inertia) throw std::runtime_error("Missing arm inertia for " + shoulderNames[i]);
      armFirstMoment[i] = inertia->Data().Pose().Pos() * inertia->Data().MassMatrix().Mass();
    }
    speed = parameter("LLE_WALK_SPEED", 0.30, 0.03, 0.55);
    period = parameter("LLE_WALK_PERIOD", 1.60, 1.2, 3.);
    clearance = parameter("LLE_WALK_CLEARANCE", 0.095, 0.035, 0.15);
    hipHeight = parameter("LLE_WALK_HIP_HEIGHT", 0.875, 0.79, 0.90);
    supportMax = parameter("LLE_WALK_SUPPORT_MAX", 0.35, 0., 0.45);
    pelvisAssist = parameter("LLE_WALK_PELVIS_ASSIST", 1., 0., 1.);
    forwardAssist = parameter("LLE_WALK_FORWARD_ASSIST", 0., 0., 1.);
    duration = parameter("LLE_WALK_DURATION", 18., 4., 3600.);
    if (const char *path = std::getenv("LLE_WALK_CONTROL_CSV")) {
      csv.open(path);
      if (!csv) throw std::runtime_error(std::string("Could not open control log ") + path);
      csv << "time_s,sim_s,hip_x_m,hip_y_m,hip_z_m,roll_rad,pitch_rad,yaw_rad,"
             "assist_fx_N,assist_fy_N,assist_fz_N,assist_tx_Nm,assist_ty_Nm,assist_tz_Nm";
      for (const std::string suffix : {"_q_rad","_ref_rad","_exo_Nm","_human_Nm"})
        for (const auto &n : names) csv << ',' << n << suffix;
      for (const std::string suffix : {"_q_rad","_ref_rad","_human_Nm"})
        for (const auto &n : shoulderNames) csv << ',' << n << suffix;
      csv << '\n' << std::setprecision(9);
    }
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context);
    node = std::make_shared<rclcpp::Node>("level_walk_controller", options);
    RCLCPP_INFO(node->get_logger(),
        "Virtual wearer: target %.3f m/s, cycle %.3f s, swing clearance %.3f m, "
        "hip height %.3f m, walk %.2f s, pelvis assist %.2f, forward assist %.2f, "
        "maximum vertical support %.1f%% of combined weight.",
        speed,period,clearance,hipHeight,duration,pelvisAssist,forwardAssist,100.*supportMax);
    states = node->create_publisher<JointMsg>("/wearer_walk/joint_states", 5);
    commands = node->create_publisher<JointMsg>("/wearer_walk/reference", 5);
    exoPub = node->create_publisher<JointMsg>("/wearer_walk/exo_torque", 5);
    humanPub = node->create_publisher<JointMsg>("/wearer_walk/human_torque", 5);
    shoulderPub = node->create_publisher<JointMsg>("/wearer_walk/shoulder_states", 5);
    pelvis = node->create_publisher<PoseMsg>("/wearer_walk/pelvis", 5);
    supportPub = node->create_publisher<WrenchMsg>("/wearer_walk/support_wrench", 5);
    statusPub = node->create_publisher<TextMsg>("/wearer_walk/command_status",
        rclcpp::QoS(8).reliable().transient_local());
    trialPub = node->create_publisher<std_msgs::msg::Header>("/wearer_walk/trial_start",
        rclcpp::QoS(1).reliable().transient_local());
    gaitPub = node->create_publisher<TextMsg>("/wearer_walk/gait_state", 5);
    cycleSub = node->create_subscription<TrajectoryMsg>("/wearer_walk/trajectory_command", 8,
        [this](TrajectoryMsg::ConstSharedPtr msg) { receiveCycle(*msg); });
    stopSub = node->create_subscription<std_msgs::msg::Empty>("/wearer_walk/stop", 2,
        [this](std_msgs::msg::Empty::ConstSharedPtr) {
          stopPending = true;
          restartAfterStop = false;
        });
    rclcpp::ExecutorOptions executorOptions;
    executorOptions.context = context;
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(executorOptions);
    executor->add_node(node);
  }

  void PreUpdate(const sim::UpdateInfo &info, ECM &ecm) override {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    const double t = static_cast<double>(ns) * 1.e-9;
    if (info.paused || t+1.e-8>=spinAt) {
      // Execute callbacks on this physics thread, including while the viewer is paused.
      executor->spin_some(std::chrono::milliseconds(1));
      spinAt = t+.01;
    }
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) return;
    const double dt = std::chrono::duration<double>(info.dt).count();
    const auto pose = base.WorldPose(ecm);
    const auto angular = base.WorldAngularVelocity(ecm);
    const auto linear = base.WorldLinearVelocity(ecm, Vec(0,0,.885));
    if (!pose || !angular || !linear) return;
    Six q{}, dq{}, ref{}, exo{}, human{};
    for (std::size_t i=0; i<6; ++i) {
      const auto *p = ecm.Component<comp::JointPosition>(joints[i]);
      const auto *v = ecm.Component<comp::JointVelocity>(joints[i]);
      if (!p || !v || p->Data().empty() || v->Data().empty()) return;
      q[i] = p->Data()[0];
      dq[i] = v->Data()[0];
    }
    const Vec hip = pose->Pos() + pose->Rot().RotateVector(Vec(0,0,.885));
    const Vec rpy = pose->Rot().Euler();
    if (!started || (restartAfterStop && gaitStage=="standing")) {
      startTime = t;
      initialHip = hip;
      stopAt = -1.;
      restartAfterStop = false;
      setRecordUntil(ecm,modelEntity,startTime+startAt+duration+2.5);
      std_msgs::msg::Header trial;
      trial.stamp = rclcpp::Time(ns,RCL_ROS_TIME);
      trial.frame_id = "world";
      trialPub->publish(trial);
      started = true;
    }
    const double elapsed = t - startTime;
    const double walkTime = elapsed - startAt;
    if (stopPending && stopAt<0.) stopAt = elapsed;
    stopPending = false;
    const double stopBlend = stopAt<0. ? 1. : 1.-smooth((elapsed-stopAt)/ramp);
    const double blend = smooth(walkTime/ramp) * smooth((duration-walkTime)/ramp) * stopBlend;
    const double pathTime = stopAt<0. ? rampIntegral(walkTime)-rampIntegral(walkTime-duration+ramp)
                                      : lastPathTime+dt*blend;
    lastPathTime = pathTime;
    if (walkTime>=duration || (stopAt>=0. && elapsed>=stopAt+ramp)) gaitStage = "standing";
    else if (stopAt>=0. || walkTime>duration-ramp) gaitStage = "stopping";
    else if (walkTime<ramp) gaitStage = "starting";
    else gaitStage = "walking";
    const double phase = walkTime / period + 0.05;
    const Six external = cycle.empty() ? Six{} : sampleCycle(cycle,phase,period);
    if (newProfile) changeTime = t;
    const double correctionWeight = 1.-smooth((t-changeTime)/.40);
    std::array<double,2> armQ{}, armDq{}, armRef{}, armTorque{};
    const auto proximalAxis = pose->Rot().RotateVector(Vec::UnitX);
    for (std::size_t side=0; side<2; ++side) {
      const auto *p = ecm.Component<comp::JointPosition>(shoulders[side]);
      const auto *v = ecm.Component<comp::JointVelocity>(shoulders[side]);
      if (p->Data().empty() || v->Data().empty()) return;
      armQ[side] = p->Data()[0];
      armDq[side] = v->Data()[0];
      // Negative at ipsilateral heel strike: that arm is behind the trunk.
      const double armPhase = 2.*pi*(phase + .5*side);
      armRef[side] = -15.*pi/180.*blend*std::cos(armPhase);
      const double refRate = haveRef ? (armRef[side]-lastArmRef[side])/dt : 0.;
      const ignition::math::Quaterniond rotation(armQ[side],0.,0.);
      const auto momentWorld = pose->Rot().RotateVector(rotation.RotateVector(armFirstMoment[side]));
      const double gravComp = momentWorld.Cross(Vec(0,0,9.81)).Dot(proximalAxis);
      armTorque[side] = std::clamp(75.*(armRef[side]-armQ[side])
                            +9.*(refRate-armDq[side])+gravComp,-25.,25.);
      ecm.Component<comp::JointForceCmd>(shoulders[side])->Data()[0] = armTorque[side];
    }
    lastArmRef = armRef;
    const double targetZ = initialHip.Z() + smooth(elapsed/1.3)*(hipHeight-initialHip.Z());
    const double vz = elapsed < 1.3 ?
        (hipHeight-initialHip.Z())*6.*(elapsed/1.3)*(1.-elapsed/1.3)/1.3 : 0.;

    Step legs[2] = {stepAt(phase, speed*period, clearance),
                    stepAt(phase+.5, speed*period, clearance)};
    const double totalWeight = std::max(1.e-5, legs[0].weight+legs[1].weight);
    const double rightLoad = (1.-blend)*.5 + blend*legs[0].weight/totalWeight;
    const double targetX = initialHip.X() + .018*(2.*rightLoad-1.);
    const double targetY = initialHip.Y() + speed*pathTime;
    // A finite rehabilitation support wrench stabilises this six-axis model
    // against falls; no link pose or velocity is prescribed. Vertical support
    // is capped as a fraction of body + apparatus weight.
    const Vec force = Vec(std::clamp(1500.*(targetX-hip.X())-220.*linear->X(),-140.,140.),
         forwardAssist*std::clamp(450.*(targetY-hip.Y())+210.*(speed*blend-linear->Y()),-140.,140.),
         std::clamp(.12*bodyWeight+1700.*(targetZ-hip.Z())+190.*(vz-linear->Z()),
                    0.,supportMax*bodyWeight)) * pelvisAssist;
    const double onFeet = bodyWeight-force.Z();
    const Vec torque = Vec(std::clamp(-1100.*rpy.X()-135.*angular->X(),-155.,155.),
        std::clamp(-1100.*rpy.Y()-130.*angular->Y()+.17*(2.*rightLoad-1.)*onFeet,-170.,170.),
        std::clamp(-420.*rpy.Z()-60.*angular->Z(),-90.,90.)) * pelvisAssist;
    base.AddWorldForce(ecm, force);
    base.AddWorldWrench(ecm, Vec::Zero, torque);

    for (std::size_t leg=0; leg<2; ++leg) {
      const std::size_t h = 3*leg;
      const double hipRollOffset = leg ? -.02 : 0.;
      const double thighAngleOffset = leg ? std::atan2(.015,.409) : 0.;
      const double l1 = leg ? std::hypot(.015,.409) : .410;
      constexpr double l2 = .403;
      const double ankleY = legs[leg].y*blend + (leg ? .015 : 0.);
      const double reach = targetZ - ankleHeight - blend*legs[leg].lift;
      const double cosine = (ankleY*ankleY+reach*reach-l1*l1-l2*l2)/(2*l1*l2);
      const double knee = -std::acos(std::clamp(cosine,-1.,1.));
      const double thigh = std::atan2(ankleY,reach) -
                          std::atan2(l2*std::sin(knee),l1+l2*std::cos(knee));
      ref[h] = thigh-thighAngleOffset-hipRollOffset-rpy.X();
      ref[h+1] = knee+thighAngleOffset;
      ref[h+2] = -rpy.X()-hipRollOffset-ref[h]-ref[h+1];
      // Quasistatic load sharing compensates the expected vertical contact
      // load. Contact forces themselves always come from the physics engine.
      const double shankAngle = rpy.X()+hipRollOffset+q[h]+q[h+1];
      const double expectedNormalForce = (leg ? 1.-rightLoad : rightLoad)*onFeet;
      const double heelToAnkleY = .018;
      const double footToKneeY = heelToAnkleY + l2*std::sin(shankAngle);
      const double footToHipY = footToKneeY +
          l1*std::sin(rpy.X()+hipRollOffset+q[h]+thighAngleOffset);
      const std::array<double,3> gravity = {-expectedNormalForce*footToHipY,
          -expectedNormalForce*footToKneeY,-expectedNormalForce*heelToAnkleY};
      constexpr std::array<double,3> kp{570.,620.,390.}, kd{31.,30.,20.};
      constexpr std::array<double,3> exoLimit{30.,30.,10.}, wearerLimit{120.,120.,90.};
      for (std::size_t j=0; j<3; ++j) {
        const auto i = h+j;
        if (!cycle.empty()) ref[i] += blend*(external[i]-ref[i]);
        if (newProfile) changeOffset[i] = haveRef ? lastRef[i]-ref[i] : 0.;
        ref[i] += correctionWeight*changeOffset[i];
        const double refRate = haveRef ? std::clamp((ref[i]-lastRef[i])/dt,-6.,6.) : 0.;
        const double requested = kp[j]*(ref[i]-q[i]) + kd[j]*(refRate-dq[i])+gravity[j];
        exo[i] = std::clamp(.30*requested,-exoLimit[j],exoLimit[j]);
        human[i] = std::clamp(requested-exo[i],-wearerLimit[j],wearerLimit[j]);
        ecm.Component<comp::JointForceCmd>(joints[i])->Data()[0] = exo[i]+human[i];
      }
    }
    newProfile = false;
    lastRef = ref;
    haveRef = true;
    if (csv.is_open() && walkTime<=duration+2. && t + 1.e-8 >= logAt) {
      csv << elapsed << ',' << t << ',' << hip.X() << ',' << hip.Y() << ',' << hip.Z()
          << ',' << rpy.X() << ',' << rpy.Y() << ',' << rpy.Z()
          << ',' << force.X() << ',' << force.Y() << ',' << force.Z()
          << ',' << torque.X() << ',' << torque.Y() << ',' << torque.Z();
      for (const auto *values : {&q,&ref,&exo,&human})
        for (double x : *values) csv << ',' << x;
      for (const auto *values : {&armQ,&armRef,&armTorque})
        for (double x : *values) csv << ',' << x;
      csv << '\n';
      if (++logRows%100==0) csv.flush();
      if (walkTime+.011 >= duration+2.) csv.flush();
      logAt = t+.01;
    }
    if (t + 1.e-8 < publishAt) return;
    publishAt = t+.04;
    const auto stamp = rclcpp::Time(ns, RCL_ROS_TIME);
    JointMsg jointsMsg;
    jointsMsg.header.stamp = stamp;
    jointsMsg.name.assign(names.begin(), names.end());
    jointsMsg.position.assign(q.begin(),q.end());
    jointsMsg.velocity.assign(dq.begin(),dq.end());
    states->publish(jointsMsg);
    jointsMsg.velocity.clear();
    jointsMsg.position.assign(ref.begin(),ref.end());
    jointsMsg.header.frame_id = commandId;
    commands->publish(jointsMsg);
    jointsMsg.header.frame_id.clear();
    TextMsg gait;
    gait.data = gaitStage;
    gaitPub->publish(gait);
    jointsMsg.position.clear();
    jointsMsg.effort.assign(exo.begin(),exo.end());
    exoPub->publish(jointsMsg);
    jointsMsg.effort.assign(human.begin(),human.end());
    humanPub->publish(jointsMsg);
    JointMsg arms;
    arms.header.stamp = stamp;
    arms.name.assign(shoulderNames.begin(),shoulderNames.end());
    arms.position.assign(armQ.begin(),armQ.end());
    arms.velocity.assign(armDq.begin(),armDq.end());
    arms.effort.assign(armTorque.begin(),armTorque.end());
    shoulderPub->publish(arms);
    PoseMsg p;
    p.header.stamp = stamp;
    p.header.frame_id = "world";
    p.pose.position.x = hip.X(); p.pose.position.y = hip.Y(); p.pose.position.z = hip.Z();
    p.pose.orientation.x = pose->Rot().X(); p.pose.orientation.y = pose->Rot().Y();
    p.pose.orientation.z = pose->Rot().Z(); p.pose.orientation.w = pose->Rot().W();
    pelvis->publish(p);
    WrenchMsg w;
    w.header = p.header;
    w.wrench.force.x=force.X(); w.wrench.force.y=force.Y(); w.wrench.force.z=force.Z();
    w.wrench.torque.x=torque.X(); w.wrench.torque.y=torque.Y(); w.wrench.torque.z=torque.Z();
    supportPub->publish(w);
  }
 private:
  void receiveCycle(const TrajectoryMsg &msg) {
    const auto &id = msg.header.frame_id;
    TextMsg ack;
    if (id.empty() || id.size()>64 ||
        id.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-")!=std::string::npos) {
      ack.data = "rejected invalid_id command id must contain 1-64 letters, digits, underscores or hyphens";
    } else {
      const auto cached = std::find_if(replies.begin(),replies.end(),
          [&](const auto &reply) {return reply.first==id;});
      if (cached!=replies.end()) {
        ack.data = cached->second;  // A retried message must not restart or replace a later gait.
      } else {
        std::vector<Keyframe> proposed;
        const auto error = readCycle(msg,period,proposed);
        if (error.empty()) {
          cycle = std::move(proposed);
          commandId = id;
          newProfile = true;
          if (gaitStage=="standing" || gaitStage=="stopping" || stopPending)
            restartAfterStop = true;
          ack.data = "accepted " + id;
        } else {
          ack.data = "rejected " + id + " " + error;
        }
        replies.emplace_back(id,ack.data);
        if (replies.size()>128) replies.pop_front();
      }
    }
    statusPub->publish(ack);
  }

  sim::Entity modelEntity{sim::kNullEntity};
  sim::Link base;
  std::array<sim::Entity,6> joints{};
  std::array<sim::Entity,2> shoulders{};
  std::array<Vec,2> armFirstMoment;
  std::array<double,2> lastArmRef{};
  Six lastRef{};
  Vec initialHip;
  bool started=false, haveRef=false;
  bool stopPending=false, restartAfterStop=false, newProfile=false;
  double stopAt=-1., lastPathTime{}, spinAt{}, changeTime=-1.;
  Six changeOffset{};
  std::string gaitStage="starting", commandId="native";
  std::vector<Keyframe> cycle;
  std::deque<std::pair<std::string,std::string>> replies;
  double speed{}, period{}, clearance{}, hipHeight{}, supportMax{}, duration{};
  double pelvisAssist{}, forwardAssist{};
  double startTime{}, publishAt{}, logAt{};
  std::size_t logRows{};
  std::ofstream csv;
  std::shared_ptr<rclcpp::Context> context;
  std::shared_ptr<rclcpp::Node> node;
  rclcpp::Subscription<TrajectoryMsg>::SharedPtr cycleSub;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stopSub;
  rclcpp::Publisher<TextMsg>::SharedPtr statusPub, gaitPub;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr trialPub;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Publisher<JointMsg>::SharedPtr states, commands, exoPub, humanPub, shoulderPub;
  rclcpp::Publisher<PoseMsg>::SharedPtr pelvis;
  rclcpp::Publisher<WrenchMsg>::SharedPtr supportPub;
};
}

IGNITION_ADD_PLUGIN(lle_walk::WearerWalk, ignition::gazebo::System,
                    lle_walk::WearerWalk::ISystemConfigure,
                    lle_walk::WearerWalk::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(lle_walk::WearerWalk, "lle_walk::WearerWalk")
