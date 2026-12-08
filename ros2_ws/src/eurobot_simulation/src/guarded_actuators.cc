#include <iostream>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <sstream>

#include <ignition/gazebo/Joint.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/double.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace excalibots
{
using namespace ignition::gazebo;
using Clock = std::chrono::steady_clock;

class GuardedActuators final : public System, public ISystemConfigure, public ISystemPreUpdate
{
 public:
  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &configuration,
                 EntityComponentManager &, EventManager &) override
  {
    model = Model(entity);
    liftWeight = 9.81 * configuration->Get<double>("lift_mass_kg");
    wheelInertia = configuration->Get<double>("wheel_inertia");
    robotMass = configuration->Get<double>("robot_mass");
    axes[2].friction = configuration->Get<double>("lift_hold_n");
    axes[3].friction = axes[4].friction = configuration->Get<double>("jaw_hold_n");
    if (!std::isfinite(wheelInertia) || wheelInertia <= 0 ||
        !std::isfinite(robotMass) || robotMass <= 0)
      Stop("invalid_wheel_configuration");
    if (!std::isfinite(liftWeight) || liftWeight <= 0.0)
      Stop("invalid_lift_mass");
    transport.Subscribe("/cmd_vel", &GuardedActuators::Drive, this);
    transport.Subscribe("/lift_cmd", &GuardedActuators::Lift, this);
    transport.Subscribe("/left_finger_cmd", &GuardedActuators::LeftJaw, this);
    transport.Subscribe("/right_finger_cmd", &GuardedActuators::RightJaw, this);
    transport.Advertise("/eurobot/simulation/actuators/arm", &GuardedActuators::Arm, this);
    transport.Subscribe("/eurobot/simulation/actuators/permit", &GuardedActuators::Permit, this);
    transport.Subscribe("/eurobot/mission_state", &GuardedActuators::Mission, this);
    joints = transport.Advertise<ignition::msgs::Model>("/eurobot/simulation/actuators/joint_states");
    fault = transport.Advertise<ignition::msgs::StringMsg>("/eurobot/simulation/actuators/cutoff");
    efforts = transport.Advertise<ignition::msgs::StringMsg>("/eurobot/simulation/actuators/effort");
    status = transport.Advertise<ignition::msgs::StringMsg>("/eurobot/simulation/actuators/status");
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex);
    const auto now = Clock::now();
    if (info.paused)
      return;

    bool measured = true;
    for (auto &axis : axes)
    {
      if (axis.entity == kNullEntity)
      {
        axis.entity = model.JointByName(ecm, axis.name);
        if (axis.entity == kNullEntity)
        {
          measured = false;
          continue;
        }
        Joint joint(axis.entity);
        joint.EnablePositionCheck(ecm);
        joint.EnableVelocityCheck(ecm);
      }
      Joint joint(axis.entity);
      const auto position = joint.Position(ecm);
      const auto velocity = joint.Velocity(ecm);
      if (!position || position->size() != 1 || !velocity || velocity->size() != 1 ||
          !std::isfinite(position->front()) || !std::isfinite(velocity->front()))
      {
        measured = false;
        continue;
      }
      axis.position = position->front();
      axis.velocity = velocity->front();
    }
    // Export one coherent measurement of all five physical axes per sample.
    // The effort loop and all watchdogs still run on every physics update.
    if (measured && (info.simTime < lastFeedback ||
                     info.simTime - lastFeedback >= std::chrono::milliseconds(20)))
    {
      ignition::msgs::Model sample;
      sample.set_name(model.Name(ecm));
      auto *stamp = sample.mutable_header()->mutable_stamp();
      const auto sec = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
      stamp->set_sec(sec.count());
      stamp->set_nsec(std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - sec).count());
      for (const auto &axis : axes)
      {
        auto *joint = sample.add_joint();
        joint->set_name(axis.name);
        joint->mutable_axis1()->set_position(axis.position);
        joint->mutable_axis1()->set_velocity(axis.velocity);
      }
      joints.Publish(sample);
      lastFeedback = info.simTime;
    }
    const auto timeout = std::chrono::milliseconds(500);

    const bool driveFresh =
        driveSeen && now - lastDrive <= timeout;

    const bool permitFresh =
        now - lastPermit <= timeout;

    const bool missionFresh =
        !missionSeen || now - lastMission <= timeout;

    ready = measured && !stopped &&
        driveFresh && permitFresh && missionFresh;

    if (running)
    {
      const char *failure = nullptr;

      if (!ready)
      {
        if (!measured)
          failure = "invalid_joint_feedback";
        else if (!driveSeen)
          failure = "drive_not_received";
        else if (!driveFresh)
          failure = "drive_heartbeat_timeout";
        else if (!permitFresh)
          failure = "permit_heartbeat_timeout";
        else if (!missionFresh)
          failure = "mission_heartbeat_timeout";
        else
          failure = "feedback_or_heartbeat";
      }
      else if (now - lastStep > timeout)
        failure = "physics_update_timeout";
      else if (info.simTime < previousTime)
        failure = "simulation_clock_reversal";
      else if (info.simTime - matchStart >= std::chrono::seconds(100))
        failure = "deadline";

      if (failure != nullptr)
      {
        Stop(failure);

        const auto ageMs = [&](Clock::time_point stamp)
        {
          return std::chrono::duration_cast<
              std::chrono::milliseconds>(now - stamp).count();
        };

        std::cerr
            << "[GuardedActuators] Cutoff: " << failure
            << " | joint_feedback_valid=" << measured
            << " | drive_seen=" << driveSeen
            << " | drive_age_ms=" << ageMs(lastDrive)
            << " | permit_age_ms=" << ageMs(lastPermit)
            << " | mission_seen=" << missionSeen
            << " | mission_age_ms=" << ageMs(lastMission)
            << " | physics_age_ms=" << ageMs(lastStep)
            << std::endl;
      }
    }
    if (stopped && !cutoffRecorded)
    {
      cutoffTime = info.simTime;
      cutoffRecorded = true;
    }

    if (armRequested && (linear != 0.0 || angular != 0.0))
      armRequested = false;
    if (armRequested && ready && !running && !stopped)
    {
      running = true;
      matchStart = info.simTime;
      armRequested = false;
      for (auto &axis : axes)
      {
        axis.target = axis.position;
        axis.integral = 0.0;
      }
    }

    std::ostringstream applied;
    for (std::size_t i = 0; i < axes.size(); ++i)
    {
      auto &axis = axes[i];
      if (axis.entity == kNullEntity)
        continue;
      double effort = 0.0;
      if (running)
      {
        if (i < 2)
        {
          const double speed = (linear + (i == 0 ? -0.12 : 0.12) * angular) / 0.04;
          const double dt = std::chrono::duration<double>(info.dt).count();
          if (dt > 0.0)
          {
            // Critically damped loaded response on two 50 ms command periods.
            // Bound discrete damping even when a wheel loses traction.
            const double inertia = wheelInertia + 0.5 * robotMass * 0.04 * 0.04;
            const double kp = std::min(20 * inertia, wheelInertia / dt);
            const double error = speed - axis.velocity;
            if (speed == 0.0 || speed * axis.previousSpeed < 0.0)
              axis.integral = 0.0;
            const double request = kp * error + axis.integral;
            if (speed != 0.0 && (std::abs(request) < 1.0 || request * error < 0.0))
              axis.integral = std::clamp(axis.integral + 100 * inertia * error * dt, -1.0, 1.0);
            effort = std::clamp(kp * error + axis.integral, -1.0, 1.0);
            axis.previousSpeed = speed;
          }
        }
        else
        {
          const double error = axis.target - axis.position;
          // Smooth the breakaway feedforward within the 1.5 mm jaw tolerance.
          const double feedforward = axis.friction * std::clamp(error / 0.0015, -1.0, 1.0);
          const double dt =
              std::chrono::duration<double>(info.dt).count();

          const double baseEffort =
              feedforward + axis.kp * error -
              axis.kd * axis.velocity +
              (i == 2 ? liftWeight : 0.0);

          // Experimental integral compensation:
          // full jaw opening only.
          constexpr double jawKi = 400.0;
          constexpr double integralLimit = 10.0;
          constexpr double activationError = 0.015;
          constexpr double integralDeadband = 0.0005;

          const bool fullJawOpening =
              i >= 3 &&
              std::abs(axis.target - axis.upper) < 1e-6;

          if (i == 2)
          {
            // Experimental bidirectional lift integral control.
            constexpr double liftKi = 300.0;
            constexpr double liftIntegralLimit = 15.0;
            constexpr double liftActivationError = 0.020;
            constexpr double liftDeadband = 0.0005;
            constexpr double travelMargin = 0.0005;

            const bool atLowerLimit =
                axis.position <= travelMargin;

            const bool atUpperLimit =
                axis.position >= axis.upper - travelMargin;

            const bool pushingIntoLimit =
                (atLowerLimit && error < 0.0) ||
                (atUpperLimit && error > 0.0);

            if (pushingIntoLimit)
            {
              axis.integral = 0.0;
            }
            else if (
                dt > 0.0 &&
                dt <= 0.01 &&
                std::abs(error) <= liftActivationError &&
                std::abs(error) > liftDeadband)
            {
              const double candidate = std::clamp(
                  axis.integral + liftKi * error * dt,
                  -liftIntegralLimit,
                  liftIntegralLimit);

              const double requested =
                  baseEffort + candidate;

              // Conditional integration:
              // prevent further actuator saturation.
              if (
                  std::abs(requested) <= axis.maxEffort ||
                  (requested > axis.maxEffort && error < 0.0) ||
                  (requested < -axis.maxEffort && error > 0.0))
              {
                axis.integral = candidate;
              }
            }

            // Prevent accumulated integral effort from
            // continuing to push into a travel limit.
            if (
                (atLowerLimit && axis.integral < 0.0) ||
                (atUpperLimit && axis.integral > 0.0))
            {
              axis.integral = 0.0;
            }
          }
          else if (!fullJawOpening)
          {
            axis.integral = 0.0;
          }
          else if (
              dt > 0.0 &&
              dt <= 0.01 &&
              std::abs(error) <= activationError &&
              std::abs(error) > integralDeadband)
          {
            const double candidate = std::clamp(
                axis.integral + jawKi * error * dt,
                0.0,
                integralLimit);

            const double requested =
                baseEffort + candidate;

            // Conditional integration: prevent windup
            // against the total actuator effort limit.
            if (
                std::abs(requested) <= axis.maxEffort ||
                requested * error < 0.0)
            {
              axis.integral = candidate;
            }
          }

          effort = std::clamp(
              baseEffort + axis.integral,
              -axis.maxEffort,
              axis.maxEffort);
        }
      }
      Joint(axis.entity).SetForce(ecm, {effort});
      applied << effort << ' ';
    }
    previousTime = info.simTime;
    lastStep = now;

    if (now - lastStatus >= std::chrono::milliseconds(100))
    {
      ignition::msgs::StringMsg message;
      message.set_data(stopped ? "CUT_OFF" : running ? "ARMED" : ready ? "READY" : "WAITING");
      status.Publish(message);
      message.set_data(applied.str());
      efforts.Publish(message);
      if (stopped)
      {
        std::ostringstream event;
        event << stopReason << ' ' << std::chrono::duration_cast<std::chrono::nanoseconds>(matchStart).count()
              << ' ' << std::chrono::duration_cast<std::chrono::nanoseconds>(cutoffTime).count();
        message.set_data(event.str());
        fault.Publish(message);
      }
      lastStatus = now;
    }
  }

 private:
  struct Axis
  {
    const char *name;
    double upper{0.0};
    double kp{0.0};
    double kd{0.0};
    double maxEffort{0.0};
    Entity entity{kNullEntity};
    double target{0.0};
    double position{0.0};
    double velocity{0.0};
    double friction{0.0}, integral{0.0}, previousSpeed{0.0};
  };

  void Stop(const char *reason)
  {
    if (!stopped)
      stopReason = reason;
    stopped = true;
    running = false;
    armRequested = false;

    for (auto &axis : axes)
      axis.integral = 0.0;
  }

  bool Arm(const ignition::msgs::Boolean &request, ignition::msgs::Boolean &reply)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!request.data())
    {
      Stop("explicit_stop");
      reply.set_data(true);
    }
    else
    {
      const bool accepted = ready && !stopped && !running && linear == 0.0 && angular == 0.0 &&
          Clock::now() - lastStep <= std::chrono::milliseconds(500);
      armRequested = accepted;
      reply.set_data(accepted);
    }
    return true;
  }

  void Mission(const ignition::msgs::StringMsg &message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    missionSeen = true;
    lastMission = Clock::now();
    if (message.data() == "SAFE_STOP" || message.data() == "MISSION_SUCCESS")
      Stop("terminal_mission");
  }

  void Permit(const ignition::msgs::Boolean &message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!message.data())
      Stop("permit_revoked");
    else
      lastPermit = Clock::now();
  }

  void Drive(const ignition::msgs::Twist &message)
  {
    std::lock_guard<std::mutex> lock(mutex);
    const double v = message.linear().x();
    const double w = message.angular().z();
    if (!std::isfinite(v) || !std::isfinite(w) || std::abs(v) > 0.40 || std::abs(w) > 2.50)
    {
      Stop("invalid_drive");
      return;
    }
    linear = v;
    angular = w;
    lastDrive = Clock::now();
    driveSeen = true;
  }

  void SetPosition(std::size_t index, double value)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!std::isfinite(value) || value < 0.0 || value > axes[index].upper)
    {
      Stop("invalid_joint_target");
      return;
    }
    if (running)
    {
      if (std::abs(axes[index].target - value) > 1e-9)
        axes[index].integral = 0.0;

      axes[index].target = value;
    }
  }

  void Lift(const ignition::msgs::Double &msg) { SetPosition(2, msg.data()); }
  void LeftJaw(const ignition::msgs::Double &msg) { SetPosition(3, msg.data()); }
  void RightJaw(const ignition::msgs::Double &msg) { SetPosition(4, msg.data()); }

  Model model{kNullEntity};
  std::array<Axis, 5> axes{{
    {"left_wheel_joint"}, {"right_wheel_joint"}, {"lift_joint", 0.242, 80., 8., 80.},
    {"left_finger_joint", 0.120, 240., 5., 30.}, {"right_finger_joint", 0.120, 240., 5., 30.}
  }};
  std::mutex mutex;
  bool running{false}, stopped{false}, ready{false}, armRequested{false}, driveSeen{false};
  double wheelInertia{}, robotMass{};
  double linear{0.0}, angular{0.0}, liftWeight{0.0};
  bool missionSeen{false}, cutoffRecorded{false};
  const char *stopReason{"none"};
  Clock::time_point lastDrive{}, lastStep{}, lastStatus{}, lastPermit{}, lastMission{};
  std::chrono::steady_clock::duration matchStart{}, previousTime{}, cutoffTime{}, lastFeedback{};
  ignition::transport::Node::Publisher status, efforts, fault, joints;
  ignition::transport::Node transport;
};
}

IGNITION_ADD_PLUGIN(excalibots::GuardedActuators, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPreUpdate)
