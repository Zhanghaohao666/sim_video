#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class DualInterceptorPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    auto readDouble = [&sdf](const std::string &key, double fallback)
    {
      return sdf->HasElement(key) ? sdf->Get<double>(key) : fallback;
    };
    auto readString = [&sdf](const std::string &key, const std::string &fallback)
    {
      return sdf->HasElement(key) ? sdf->Get<std::string>(key) : fallback;
    };

    this->striker_.model = model;
    this->striker_.modelName = this->striker_.model->GetName();
    this->world_ = this->striker_.model->GetWorld();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->attacker_.modelName = readString("attacker_model", "fast_attacker_drone");
    this->wing_.modelName = readString("wing_model", "wing_interceptor_drone");

    this->attackerStartupDelay_ = std::max(readDouble("attacker_startup_delay", 0.5), 0.0);
    this->attackerTakeoffHeight_ = std::max(readDouble("attacker_takeoff_height", 7.2), 1.0);
    this->attackerTakeoffDuration_ = std::max(readDouble("attacker_takeoff_duration", 2.7), 0.5);
    this->attackerCruiseSpeed_ = std::max(readDouble("attacker_cruise_speed", 6.45), 1.0);
    this->attackerPostTargetMargin_ = std::max(readDouble("attacker_post_target_margin", 11.0), 1.0);
    this->attackWaveAmplitude_ = std::max(readDouble("attack_wave_amplitude", 7.4), 0.0);
    this->attackWaveCycles_ = std::max(readDouble("attack_wave_cycles", 5.2), 0.0);
    this->attackVerticalAmplitude_ = std::max(readDouble("attack_vertical_amplitude", 2.0), 0.0);
    this->attackVerticalCycles_ = std::max(readDouble("attack_vertical_cycles", 3.2), 0.0);
    this->attackDetectionProgress_ = Clamp(readDouble("attack_detection_progress", 0.05), 0.02, 0.95);
    this->interceptorLaunchDelayAfterEntry_ =
        std::max(readDouble("interceptor_launch_delay_after_entry", 1.5), 0.0);

    this->attackerIngressPoint_.X() = readDouble("attacker_ingress_x", -14.0);
    this->attackerIngressPoint_.Y() = readDouble("attacker_ingress_y", -5.8);
    this->attackerIngressPoint_.Z() = readDouble("attacker_ingress_z", 7.2);

    this->attackTarget_.X() = readDouble("attack_target_x", 24.0);
    this->attackTarget_.Y() = readDouble("attack_target_y", 6.0);
    this->attackTarget_.Z() = readDouble("attack_target_z", 6.9);

    this->strikerScrambleDelay_ = std::max(readDouble("striker_scramble_delay", 0.0), 0.0);
    this->strikerTakeoffHeight_ = std::max(readDouble("striker_takeoff_height", 8.3), 1.0);
    this->strikerTakeoffDuration_ = std::max(readDouble("striker_takeoff_duration", 1.6), 0.5);
    this->strikerCruiseSpeed_ = std::max(readDouble("striker_cruise_speed", 5.55), 1.0);
    this->strikerTerminalSpeed_ = std::max(readDouble("striker_terminal_speed", 6.18), 1.0);
    this->strikerShadowDuration_ = std::max(readDouble("striker_shadow_duration", 3.4), 0.5);
    this->strikerShadowDistance_ = std::max(readDouble("striker_shadow_distance", 6.2), 0.3);
    this->strikerShadowLateral_ = readDouble("striker_shadow_lateral", 5.1);
    this->forceImpactTime_ = std::max(readDouble("force_impact_time", 2.7), 0.5);

    this->strikerRoutePoint_.X() = readDouble("striker_route_x", 6.0);
    this->strikerRoutePoint_.Y() = readDouble("striker_route_y", 6.8);
    this->strikerRoutePoint_.Z() = readDouble("striker_route_z", 8.6);

    this->wingScrambleDelay_ = std::max(readDouble("wing_scramble_delay", 0.0), 0.0);
    this->wingTakeoffHeight_ = std::max(readDouble("wing_takeoff_height", 7.8), 1.0);
    this->wingTakeoffDuration_ = std::max(readDouble("wing_takeoff_duration", 1.9), 0.5);
    this->wingCruiseSpeed_ = std::max(readDouble("wing_cruise_speed", 5.45), 1.0);
    this->wingBlockLead_ = readDouble("wing_block_lead", 10.4);
    this->wingBlockLateral_ = readDouble("wing_block_lateral", -7.0);
    this->wingBlockAltitudeOffset_ = readDouble("wing_block_altitude_offset", 0.9);
    this->wingReturnAltitude_ = std::max(readDouble("wing_return_altitude", 6.2), 1.0);
    this->wingLandingRate_ = std::max(readDouble("wing_landing_rate", 1.0), 0.2);

    this->wingRoutePoint_.X() = readDouble("wing_route_x", 9.5);
    this->wingRoutePoint_.Y() = readDouble("wing_route_y", -8.4);
    this->wingRoutePoint_.Z() = readDouble("wing_route_z", 8.2);

    this->safeSeparation_ = std::max(readDouble("safe_separation", 1.25), 0.3);
    this->impactDistance_ = std::max(readDouble("impact_distance", 0.74), 0.15);
    this->entangledChaseDuration_ = std::max(readDouble("entangled_chase_duration", 3.2), 0.4);
    this->entangledSinkRate_ = std::max(readDouble("entangled_sink_rate", 3.2), 0.2);
    this->entangledDrag_ = std::max(readDouble("entangled_drag", 0.22), 0.0);
    this->entangledGroundZ_ = std::max(readDouble("entangled_ground_z", 0.18), 0.0);

    this->InitializeVehicle(this->striker_, this->striker_.model);

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&DualInterceptorPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  struct GuidanceTarget
  {
    ignition::math::Vector3d position{0.0, 0.0, 0.0};
    ignition::math::Vector3d feedforwardVelocity{0.0, 0.0, 0.0};
    double preferredYaw{0.0};
    double horizontalSpeedLimit{3.0};
    double verticalSpeedLimit{2.0};
    double horizontalAcceleration{4.0};
    double verticalAcceleration{4.0};
    double maxYawRate{1.4};
    double rotorBase{0.40};
  };

  struct Command
  {
    ignition::math::Vector3d position{0.0, 0.0, 0.0};
    ignition::math::Vector3d velocity{0.0, 0.0, 0.0};
    double yaw{0.0};
    double roll{0.0};
    double pitch{0.0};
    double rotorThrust{0.0};
  };

  struct VehicleState
  {
    std::string modelName;
    physics::ModelPtr model;
    std::array<physics::JointPtr, 4> rotors;
    ignition::math::Vector3d origin{0.0, 0.0, 0.0};
    ignition::math::Vector3d velocityState{0.0, 0.0, 0.0};
    double homeYaw{0.0};
    double yawState{0.0};
    double rotorVisualSpeed{0.0};
    bool ready{false};
  };

  enum class AttackerStage
  {
    kHold,
    kTakeoff,
    kIngress,
    kAttackRun,
    kEntangled,
    kDown,
  };

  enum class StrikerStage
  {
    kStandby,
    kTakeoff,
    kRoute,
    kShadow,
    kCommit,
    kEntangled,
  };

  enum class WingStage
  {
    kStandby,
    kTakeoff,
    kRoute,
    kBlock,
    kReturn,
    kLand,
    kSettled,
  };

  static constexpr double kPi = 3.14159265358979323846;

  static double Clamp(double value, double lower, double upper)
  {
    return std::max(lower, std::min(value, upper));
  }

  static double MoveTowards(double current, double target, double maxDelta)
  {
    if (std::abs(target - current) <= maxDelta)
    {
      return target;
    }
    return current + (target > current ? maxDelta : -maxDelta);
  }

  static double SmoothBlend(double phase)
  {
    phase = Clamp(phase, 0.0, 1.0);
    return phase * phase * phase * (phase * (phase * 6.0 - 15.0) + 10.0);
  }

  static double WrapAngle(double angle)
  {
    while (angle > kPi)
    {
      angle -= 2.0 * kPi;
    }
    while (angle < -kPi)
    {
      angle += 2.0 * kPi;
    }
    return angle;
  }

  static ignition::math::Vector3d RightDirection(const ignition::math::Vector3d &forward)
  {
    ignition::math::Vector3d right(-forward.Y(), forward.X(), 0.0);
    if (right.Length() < 1e-6)
    {
      right = ignition::math::Vector3d(0.0, 1.0, 0.0);
    }
    right.Normalize();
    return right;
  }

  static ignition::math::Vector3d HorizontalDirectionFromYaw(double yaw)
  {
    return ignition::math::Vector3d(std::cos(yaw), std::sin(yaw), 0.0);
  }

  static double HorizontalDistance(const ignition::math::Vector3d &a, const ignition::math::Vector3d &b)
  {
    return std::hypot(a.X() - b.X(), a.Y() - b.Y());
  }

  static double ThreatWeight(double distance, double innerDistance, double outerDistance)
  {
    if (distance <= innerDistance)
    {
      return 1.0;
    }
    if (distance >= outerDistance)
    {
      return 0.0;
    }
    return 1.0 - (distance - innerDistance) / std::max(outerDistance - innerDistance, 1e-6);
  }

  bool InterceptorsClearedToLaunch() const
  {
    return this->targetDetected_ && this->attackerEnteredScene_ &&
           this->scenarioTime_ >= this->attackerEntryTime_ + this->interceptorLaunchDelayAfterEntry_;
  }

  static const char *AttackerStageName(AttackerStage stage)
  {
    switch (stage)
    {
      case AttackerStage::kHold:
        return "hold";
      case AttackerStage::kTakeoff:
        return "takeoff";
      case AttackerStage::kIngress:
        return "ingress";
      case AttackerStage::kAttackRun:
        return "attack_run";
      case AttackerStage::kEntangled:
        return "entangled";
      case AttackerStage::kDown:
      default:
        return "down";
    }
  }

  static const char *StrikerStageName(StrikerStage stage)
  {
    switch (stage)
    {
      case StrikerStage::kStandby:
        return "standby";
      case StrikerStage::kTakeoff:
        return "takeoff";
      case StrikerStage::kRoute:
        return "route";
      case StrikerStage::kShadow:
        return "shadow";
      case StrikerStage::kCommit:
        return "commit";
      case StrikerStage::kEntangled:
      default:
        return "entangled";
    }
  }

  static const char *WingStageName(WingStage stage)
  {
    switch (stage)
    {
      case WingStage::kStandby:
        return "standby";
      case WingStage::kTakeoff:
        return "takeoff";
      case WingStage::kRoute:
        return "route";
      case WingStage::kBlock:
        return "block";
      case WingStage::kReturn:
        return "return";
      case WingStage::kLand:
        return "land";
      case WingStage::kSettled:
      default:
        return "settled";
    }
  }

  void InitializeVehicle(VehicleState &vehicle, const physics::ModelPtr &model)
  {
    if (!model)
    {
      return;
    }

    vehicle.model = model;
    this->ConfigureModel(vehicle.model, vehicle.rotors);
    const auto pose = vehicle.model->WorldPose();
    vehicle.origin = pose.Pos();
    vehicle.homeYaw = pose.Rot().Yaw();
    vehicle.yawState = vehicle.homeYaw;
    vehicle.velocityState = ignition::math::Vector3d::Zero;
    vehicle.rotorVisualSpeed = 0.0;
    vehicle.ready = true;
  }

  bool ResolveVehicle(VehicleState &vehicle)
  {
    if (!vehicle.model)
    {
      vehicle.model = this->world_->ModelByName(vehicle.modelName);
    }
    if (!vehicle.model)
    {
      return false;
    }
    if (!vehicle.ready)
    {
      this->InitializeVehicle(vehicle, vehicle.model);
    }
    return true;
  }

  bool ResolveScenarioAssets()
  {
    if (!this->ResolveVehicle(this->attacker_))
    {
      return false;
    }
    if (!this->ResolveVehicle(this->wing_))
    {
      return false;
    }

    if (!this->attackPathReady_)
    {
      ignition::math::Vector3d attackDirection = this->attackTarget_ - this->attackerIngressPoint_;
      attackDirection.Z() = 0.0;
      if (attackDirection.Length() < 1e-6)
      {
        attackDirection = HorizontalDirectionFromYaw(this->attacker_.homeYaw);
      }
      attackDirection.Normalize();

      this->attackPathDirection_ = attackDirection;
      this->attackPathRight_ = RightDirection(attackDirection);
      this->attackExitPoint_ = this->attackTarget_ + attackDirection * this->attackerPostTargetMargin_;
      this->attackExitPoint_.Z() = this->attackTarget_.Z();
      this->attackRunLength_ =
          std::max(HorizontalDistance(this->attackerIngressPoint_, this->attackExitPoint_), 1.0);
      this->attackPathReady_ = true;
    }

    if (!this->scenarioReadyLogged_)
    {
      std::cout << "[dual_interceptor_demo] attacker locked: " << this->attacker_.modelName << std::endl;
      std::cout << "[dual_interceptor_demo] wing locked: " << this->wing_.modelName << std::endl;
      std::cout << "[dual_interceptor_demo] attacker -> " << AttackerStageName(this->attackerStage_) << std::endl;
      std::cout << "[dual_interceptor_demo] striker -> " << StrikerStageName(this->strikerStage_) << std::endl;
      std::cout << "[dual_interceptor_demo] wing -> " << WingStageName(this->wingStage_) << std::endl;
      this->scenarioReadyLogged_ = true;
    }

    return true;
  }

  void ConfigureModel(const physics::ModelPtr &model, std::array<physics::JointPtr, 4> &rotors)
  {
    if (!model)
    {
      return;
    }

    for (const auto &link : model->GetLinks())
    {
      link->SetGravityMode(false);
      link->SetKinematic(true);
    }

    for (size_t i = 0; i < rotors.size(); ++i)
    {
      rotors[i] = model->GetJoint("rotor_" + std::to_string(i) + "_joint");
      if (rotors[i])
      {
        rotors[i]->SetParam("fmax", 0u, 3.0);
      }
    }
  }

  void TriggerDetection()
  {
    if (this->targetDetected_)
    {
      return;
    }

    this->targetDetected_ = true;
    this->detectionTime_ = this->scenarioTime_;
    std::cout << "[dual_interceptor_demo] defense radar locked fast attacker" << std::endl;
  }

  void TransitionAttackerStage(AttackerStage stage)
  {
    if (this->attackerStage_ == stage)
    {
      return;
    }
    this->attackerStage_ = stage;
    if (stage == AttackerStage::kIngress && !this->attackerEnteredScene_)
    {
      this->attackerEnteredScene_ = true;
      this->attackerEntryTime_ = this->scenarioTime_;
    }
    std::cout << "[dual_interceptor_demo] attacker -> " << AttackerStageName(stage)
              << " @ t=" << this->scenarioTime_ << "s" << std::endl;
  }

  void TransitionStrikerStage(StrikerStage stage)
  {
    if (this->strikerStage_ == stage)
    {
      return;
    }
    this->strikerStage_ = stage;
    if (stage == StrikerStage::kRoute)
    {
      this->strikerRouteStartTime_ = this->scenarioTime_;
    }
    if (stage == StrikerStage::kShadow)
    {
      this->shadowStartTime_ = this->scenarioTime_;
    }
    if (stage == StrikerStage::kCommit)
    {
      this->commitStartTime_ = this->scenarioTime_;
    }
    std::cout << "[dual_interceptor_demo] striker -> " << StrikerStageName(stage)
              << " @ t=" << this->scenarioTime_ << "s" << std::endl;
  }

  void TransitionWingStage(WingStage stage)
  {
    if (this->wingStage_ == stage)
    {
      return;
    }
    this->wingStage_ = stage;
    if (stage == WingStage::kRoute)
    {
      this->wingRouteStartTime_ = this->scenarioTime_;
    }
    if (stage == WingStage::kBlock)
    {
      this->wingBlockStartTime_ = this->scenarioTime_;
    }
    std::cout << "[dual_interceptor_demo] wing -> " << WingStageName(stage)
              << " @ t=" << this->scenarioTime_ << "s" << std::endl;
  }

  bool ReachedWaypoint(const ignition::math::Vector3d &position,
                       const ignition::math::Vector3d &target,
                       double horizontalTolerance,
                       double verticalTolerance) const
  {
    return HorizontalDistance(position, target) < horizontalTolerance &&
           std::abs(position.Z() - target.Z()) < verticalTolerance;
  }

  double HeadingForVector(const ignition::math::Vector3d &vector, double fallbackYaw) const
  {
    if (std::hypot(vector.X(), vector.Y()) < 1e-5)
    {
      return fallbackYaw;
    }
    return std::atan2(vector.Y(), vector.X());
  }

  ignition::math::Vector3d NormalizeHorizontal(
      const ignition::math::Vector3d &vector, const ignition::math::Vector3d &fallback) const
  {
    ignition::math::Vector3d horizontal(vector.X(), vector.Y(), 0.0);
    if (horizontal.Length() < 1e-6)
    {
      horizontal = ignition::math::Vector3d(fallback.X(), fallback.Y(), 0.0);
    }
    if (horizontal.Length() < 1e-6)
    {
      horizontal = ignition::math::Vector3d(1.0, 0.0, 0.0);
    }
    horizontal.Normalize();
    return horizontal;
  }

  ignition::math::Vector3d AttackRunPoint(double distance) const
  {
    if (distance >= this->attackRunLength_)
    {
      return this->attackExitPoint_ + this->attackPathDirection_ * (distance - this->attackRunLength_);
    }

    const double phase = Clamp(distance / this->attackRunLength_, 0.0, 1.0);
    const auto interpolate = [](const ignition::math::Vector3d &a,
                                const ignition::math::Vector3d &b,
                                double t) { return a + (b - a) * t; };

    const ignition::math::Vector3d p0 = this->attackerIngressPoint_;
    const ignition::math::Vector3d p1 =
        p0 + this->attackPathDirection_ * (0.18 * this->attackRunLength_) +
        this->attackPathRight_ * (1.00 * this->attackWaveAmplitude_ + 0.9) +
        ignition::math::Vector3d(0.0, 0.0, 0.90 * this->attackVerticalAmplitude_ + 0.35);
    const ignition::math::Vector3d p2 =
        p0 + this->attackPathDirection_ * (0.42 * this->attackRunLength_) -
        this->attackPathRight_ * (1.28 * this->attackWaveAmplitude_ + 1.2) +
        ignition::math::Vector3d(0.0, 0.0, -0.75 * this->attackVerticalAmplitude_ - 0.25);
    const ignition::math::Vector3d p3 =
        p0 + this->attackPathDirection_ * (0.68 * this->attackRunLength_) +
        this->attackPathRight_ * (0.76 * this->attackWaveAmplitude_ + 1.0) +
        ignition::math::Vector3d(0.0, 0.0, 0.52 * this->attackVerticalAmplitude_ + 0.18);
    const ignition::math::Vector3d p4 = this->attackExitPoint_;

    ignition::math::Vector3d point;
    if (phase < 0.20)
    {
      point = interpolate(p0, p1, SmoothBlend(phase / 0.20));
    }
    else if (phase < 0.50)
    {
      point = interpolate(p1, p2, SmoothBlend((phase - 0.20) / 0.30));
    }
    else if (phase < 0.78)
    {
      point = interpolate(p2, p3, SmoothBlend((phase - 0.50) / 0.28));
    }
    else
    {
      point = interpolate(p3, p4, SmoothBlend((phase - 0.78) / 0.22));
    }

    const double envelope = std::sin(kPi * phase);
    const double secondaryLateral =
        0.30 * this->attackWaveAmplitude_ * envelope *
        std::sin(2.0 * kPi * (this->attackWaveCycles_ + 1.2) * phase + 0.30);
    const double secondaryVertical =
        0.18 * this->attackVerticalAmplitude_ * envelope *
        std::cos(2.0 * kPi * (this->attackVerticalCycles_ + 1.3) * phase - 0.20);
    point += this->attackPathRight_ * secondaryLateral;
    point.Z() += secondaryVertical;
    return point;
  }

  void AnimateRotors(std::array<physics::JointPtr, 4> &rotors,
                     double &visualSpeed,
                     double dt,
                     double thrustRatio)
  {
    thrustRatio = Clamp(thrustRatio, 0.0, 1.0);
    const double targetSpin = 150.0 + 900.0 * std::sqrt(thrustRatio);
    const double alpha = Clamp(dt / 0.04, 0.0, 1.0);
    visualSpeed += alpha * (targetSpin - visualSpeed);

    for (size_t i = 0; i < rotors.size(); ++i)
    {
      if (!rotors[i])
      {
        continue;
      }
      rotors[i]->SetVelocity(0u, this->rotorDirections_[i] * visualSpeed);
    }
  }

  void ApplyCommand(const physics::ModelPtr &model,
                    const Command &command,
                    std::array<physics::JointPtr, 4> &rotors,
                    double &rotorVisualSpeed,
                    double dt)
  {
    if (!model)
    {
      return;
    }

    model->SetLinearVel(command.velocity);
    model->SetAngularVel(ignition::math::Vector3d(0.0, 0.0, 0.0));
    model->SetWorldPose(ignition::math::Pose3d(
        command.position,
        ignition::math::Quaterniond(command.roll, command.pitch, WrapAngle(command.yaw))));
    this->AnimateRotors(rotors, rotorVisualSpeed, dt, command.rotorThrust);
  }

  Command TrackGuidance(const physics::ModelPtr &model,
                        ignition::math::Vector3d &velocityState,
                        double &yawState,
                        const GuidanceTarget &target,
                        double dt) const
  {
    const auto currentPose = model->WorldPose();
    const ignition::math::Vector3d error = target.position - currentPose.Pos();

    ignition::math::Vector3d desiredVelocity = target.feedforwardVelocity;
    desiredVelocity.X() += 1.04 * error.X();
    desiredVelocity.Y() += 1.04 * error.Y();
    desiredVelocity.Z() += 1.30 * error.Z();

    ignition::math::Vector3d desiredHorizontal(desiredVelocity.X(), desiredVelocity.Y(), 0.0);
    const double horizontalNorm = desiredHorizontal.Length();
    if (horizontalNorm > target.horizontalSpeedLimit && horizontalNorm > 1e-6)
    {
      desiredHorizontal *= target.horizontalSpeedLimit / horizontalNorm;
      desiredVelocity.X() = desiredHorizontal.X();
      desiredVelocity.Y() = desiredHorizontal.Y();
    }
    desiredVelocity.Z() = Clamp(desiredVelocity.Z(), -target.verticalSpeedLimit, target.verticalSpeedLimit);

    velocityState.X() =
        MoveTowards(velocityState.X(), desiredVelocity.X(), target.horizontalAcceleration * dt);
    velocityState.Y() =
        MoveTowards(velocityState.Y(), desiredVelocity.Y(), target.horizontalAcceleration * dt);
    velocityState.Z() = MoveTowards(velocityState.Z(), desiredVelocity.Z(), target.verticalAcceleration * dt);

    ignition::math::Vector3d nextPosition = currentPose.Pos() + velocityState * dt;
    const ignition::math::Vector3d residual = target.position - nextPosition;
    if (residual.Length() < 0.12 && target.feedforwardVelocity.Length() < 0.35)
    {
      nextPosition = target.position;
      velocityState *= 0.55;
      if (velocityState.Length() < 0.05)
      {
        velocityState = ignition::math::Vector3d::Zero;
      }
    }

    double desiredYaw = target.preferredYaw;
    if (std::hypot(velocityState.X(), velocityState.Y()) > 0.12)
    {
      desiredYaw = std::atan2(velocityState.Y(), velocityState.X());
    }
    yawState = WrapAngle(
        yawState + Clamp(WrapAngle(desiredYaw - yawState), -target.maxYawRate * dt, target.maxYawRate * dt));

    Command command;
    command.position = nextPosition;
    command.velocity = velocityState;
    command.yaw = yawState;

    const auto forward = HorizontalDirectionFromYaw(command.yaw);
    const auto right = RightDirection(forward);
    const double forwardSpeed = command.velocity.Dot(forward);
    const double lateralSpeed = command.velocity.Dot(right);

    command.roll = Clamp(0.048 * lateralSpeed, -0.18, 0.18);
    command.pitch = Clamp(-0.040 * forwardSpeed, -0.20, 0.20);
    command.rotorThrust = Clamp(
        target.rotorBase + 0.013 * std::hypot(command.velocity.X(), command.velocity.Y()) +
            0.03 * std::abs(command.velocity.Z()),
        0.18,
        0.92);
    return command;
  }

  GuidanceTarget UpdateAttacker(double dt)
  {
    const auto currentPose = this->attacker_.model->WorldPose();
    const auto strikerPose = this->striker_.model ? this->striker_.model->WorldPose() : ignition::math::Pose3d();
    const auto wingPose = this->wing_.model ? this->wing_.model->WorldPose() : ignition::math::Pose3d();
    GuidanceTarget target;
    target.preferredYaw = this->attacker_.yawState;
    target.horizontalSpeedLimit = this->attackerCruiseSpeed_;
    target.verticalSpeedLimit = 2.0;
    target.horizontalAcceleration = 3.4;
    target.verticalAcceleration = 3.0;
    target.maxYawRate = 1.2;
    target.rotorBase = 0.48;

    if (this->attackerStage_ == AttackerStage::kHold)
    {
      if (this->scenarioTime_ >= this->attackerStartupDelay_)
      {
        this->TransitionAttackerStage(AttackerStage::kTakeoff);
      }
      target.position = this->attacker_.origin;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = this->attacker_.homeYaw;
      target.horizontalSpeedLimit = 0.4;
      target.verticalSpeedLimit = 0.8;
      target.horizontalAcceleration = 2.0;
      target.verticalAcceleration = 2.4;
      target.maxYawRate = 0.8;
      target.rotorBase = 0.22;
      return target;
    }

    if (this->attackerStage_ == AttackerStage::kTakeoff)
    {
      const ignition::math::Vector3d targetPosition =
          this->attacker_.origin + ignition::math::Vector3d(0.0, 0.0, this->attackerTakeoffHeight_);
      const double verticalSpeed = this->attackerTakeoffHeight_ / this->attackerTakeoffDuration_;
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.08, 0.10))
      {
        this->TransitionAttackerStage(AttackerStage::kIngress);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = ignition::math::Vector3d(0.0, 0.0, verticalSpeed);
      target.preferredYaw = this->attacker_.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = verticalSpeed * 1.10;
      target.horizontalAcceleration = 2.4;
      target.verticalAcceleration = 3.1;
      target.maxYawRate = 0.9;
      target.rotorBase = 0.66;
      return target;
    }

    if (this->attackerStage_ == AttackerStage::kIngress)
    {
      if (!this->targetDetected_)
      {
        this->TriggerDetection();
      }
      const auto ingressDirection = this->NormalizeHorizontal(
          this->attackerIngressPoint_ - currentPose.Pos(), HorizontalDirectionFromYaw(this->attacker_.homeYaw));
      if (this->ReachedWaypoint(currentPose.Pos(), this->attackerIngressPoint_, 0.35, 0.20))
      {
        this->attackRunDistance_ = 0.0;
        this->TransitionAttackerStage(AttackerStage::kAttackRun);
      }
      target.position = this->attackerIngressPoint_;
      target.feedforwardVelocity = ingressDirection * (this->attackerCruiseSpeed_ * 0.88);
      target.preferredYaw = this->HeadingForVector(ingressDirection, this->attacker_.homeYaw);
      target.horizontalSpeedLimit = this->attackerCruiseSpeed_ * 1.02;
      target.verticalSpeedLimit = 1.7;
      target.horizontalAcceleration = 3.0;
      target.verticalAcceleration = 2.6;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.52;
      return target;
    }

    this->attackRunDistance_ += this->attackerCruiseSpeed_ * dt;
    ignition::math::Vector3d targetPoint = this->AttackRunPoint(this->attackRunDistance_);
    ignition::math::Vector3d lookaheadPoint = this->AttackRunPoint(this->attackRunDistance_ + 4.5);
    const double attackProgress = Clamp(this->attackRunDistance_ / this->attackRunLength_, 0.0, 1.0);
    if (!this->targetDetected_ && attackProgress >= this->attackDetectionProgress_)
    {
      this->TriggerDetection();
    }

    const double evasiveClock = std::max(this->scenarioTime_ - this->attackerEntryTime_, 0.0);
    const bool strikerPressing =
        this->strikerStage_ != StrikerStage::kStandby && this->strikerStage_ != StrikerStage::kEntangled;
    const bool wingPressing =
        this->wingStage_ != WingStage::kStandby && this->wingStage_ != WingStage::kReturn &&
        this->wingStage_ != WingStage::kLand && this->wingStage_ != WingStage::kSettled;
    const bool strikerDriving =
        this->strikerStage_ == StrikerStage::kShadow || this->strikerStage_ == StrikerStage::kCommit;
    const bool wingGateSet = this->wingStage_ == WingStage::kBlock;
    const double blockSign = this->wingBlockLateral_ >= 0.0 ? 1.0 : -1.0;
    const double trapBlend = strikerDriving && wingGateSet ? 1.0 : 0.0;

    const double strikerDistance =
        strikerPressing ? (strikerPose.Pos() - currentPose.Pos()).Length() : 1e9;
    const double wingDistance = wingPressing ? (wingPose.Pos() - currentPose.Pos()).Length() : 1e9;
    const double strikerThreat = ThreatWeight(strikerDistance, 6.0, 30.0);
    const double wingThreat = ThreatWeight(wingDistance, 6.0, 32.0);
    const double combinedThreat = Clamp(0.60 * strikerThreat + 0.80 * wingThreat, 0.0, 1.5);

    const auto signedThreatBias = [&](const ignition::math::Vector3d &threatPosition, double weight)
    {
      if (weight <= 1e-6)
      {
        return 0.0;
      }
      const ignition::math::Vector3d delta = currentPose.Pos() - threatPosition;
      const double sign = delta.Dot(this->attackPathRight_) >= 0.0 ? 1.0 : -1.0;
      return sign * weight;
    };

    const double escapeBias =
        signedThreatBias(strikerPose.Pos(), strikerThreat) + 1.15 * signedThreatBias(wingPose.Pos(), wingThreat);
    const double trapLateralTarget = blockSign * (1.15 + 0.30 * attackProgress);
    const double lateralTrack =
        trapBlend > 0.0 ? (targetPoint - this->AttackRunPoint(this->attackRunDistance_)).Dot(this->attackPathRight_) : 0.0;
    const double corridorBias = trapBlend > 0.0 ? Clamp(trapLateralTarget - lateralTrack, -1.5, 1.5) : 0.0;
    const double weave =
        std::sin(1.55 * evasiveClock + 0.55) + 0.55 * std::sin(4.25 * evasiveClock - 0.35) +
        0.22 * std::cos(7.2 * evasiveClock + 0.18);
    const double snapJink = std::sin(2.0 * kPi * (this->attackWaveCycles_ + 2.2) * attackProgress + 0.7);
    const double weaveScale = 1.0 - 0.22 * trapBlend;
    const double lateralEvasion =
        (0.75 + 2.35 * combinedThreat) * weave * weaveScale + 1.55 * escapeBias +
        0.95 * combinedThreat * snapJink * (1.0 - 0.18 * trapBlend) + 1.10 * corridorBias;
    const double verticalEvasion =
        (0.28 + 0.84 * combinedThreat) * std::sin(3.05 * evasiveClock + 0.85) * (1.0 - 0.10 * trapBlend) +
        0.35 * std::cos(5.40 * evasiveClock - 0.15);

    targetPoint += this->attackPathRight_ * lateralEvasion;
    targetPoint.Z() += verticalEvasion;
    lookaheadPoint += this->attackPathRight_ * (0.85 * lateralEvasion + 0.60 * escapeBias);
    lookaheadPoint.Z() += 0.65 * verticalEvasion;
    if (trapBlend > 0.0)
    {
      ignition::math::Vector3d trapPocket =
          this->AttackRunPoint(this->attackRunDistance_ + 2.6) +
          this->attackPathRight_ * (blockSign * 1.25) +
          ignition::math::Vector3d(0.0, 0.0, 0.18);
      ignition::math::Vector3d trapLookahead =
          this->AttackRunPoint(this->attackRunDistance_ + 5.2) +
          this->attackPathRight_ * (blockSign * 1.05) +
          ignition::math::Vector3d(0.0, 0.0, 0.12);
      targetPoint = targetPoint * (1.0 - 0.48 * trapBlend) + trapPocket * (0.48 * trapBlend);
      lookaheadPoint = lookaheadPoint * (1.0 - 0.58 * trapBlend) + trapLookahead * (0.58 * trapBlend);
    }
    targetPoint.Z() = Clamp(targetPoint.Z(), 5.2, 10.0);
    lookaheadPoint.Z() = Clamp(lookaheadPoint.Z(), 5.1, 10.2);

    auto runDirection =
        this->NormalizeHorizontal(lookaheadPoint - targetPoint, HorizontalDirectionFromYaw(this->attacker_.yawState));
    target.position = targetPoint;
    target.feedforwardVelocity = runDirection * this->attackerCruiseSpeed_;
    target.feedforwardVelocity.Z() = Clamp((lookaheadPoint.Z() - targetPoint.Z()) * 0.90, -1.0, 1.0);
    target.preferredYaw = this->HeadingForVector(runDirection, currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->attackerCruiseSpeed_ * 1.08;
    target.verticalSpeedLimit = 1.7;
    target.horizontalAcceleration = 3.2;
    target.verticalAcceleration = 2.4;
    target.maxYawRate = 1.2;
    target.rotorBase = 0.46;
    return target;
  }

  GuidanceTarget UpdateStriker(const Command &attackerCommand)
  {
    const auto currentPose = this->striker_.model->WorldPose();
    const auto attackerPose = this->attacker_.model->WorldPose();
    const double attackerYaw = this->HeadingForVector(attackerCommand.velocity, attackerCommand.yaw);
    const auto attackerForward = HorizontalDirectionFromYaw(attackerYaw);
    const auto attackerRight = RightDirection(attackerForward);
    const double blockSign = this->wingBlockLateral_ >= 0.0 ? 1.0 : -1.0;
    const double pressureSign = -blockSign;

    GuidanceTarget target;
    target.preferredYaw = this->striker_.yawState;
    target.horizontalSpeedLimit = this->strikerCruiseSpeed_;
    target.verticalSpeedLimit = 2.5;
    target.horizontalAcceleration = 4.0;
    target.verticalAcceleration = 4.0;
    target.maxYawRate = 1.8;
    target.rotorBase = 0.60;

    if (this->strikerStage_ == StrikerStage::kStandby)
    {
      if (this->InterceptorsClearedToLaunch() &&
          this->scenarioTime_ >= this->attackerEntryTime_ + this->interceptorLaunchDelayAfterEntry_ +
                                     this->strikerScrambleDelay_)
      {
        this->TransitionStrikerStage(StrikerStage::kTakeoff);
      }
      target.position = this->striker_.origin;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = this->striker_.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = 0.8;
      target.horizontalAcceleration = 2.4;
      target.verticalAcceleration = 2.8;
      target.maxYawRate = 0.9;
      target.rotorBase = 0.18;
      return target;
    }

    if (this->strikerStage_ == StrikerStage::kTakeoff)
    {
      const ignition::math::Vector3d targetPosition =
          this->striker_.origin + ignition::math::Vector3d(0.0, 0.0, this->strikerTakeoffHeight_);
      const double verticalSpeed = this->strikerTakeoffHeight_ / this->strikerTakeoffDuration_;
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.08, 0.12))
      {
        this->TransitionStrikerStage(StrikerStage::kRoute);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = ignition::math::Vector3d(0.0, 0.0, verticalSpeed);
      target.preferredYaw = this->striker_.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = verticalSpeed * 1.08;
      target.horizontalAcceleration = 2.8;
      target.verticalAcceleration = 3.4;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.68;
      return target;
    }

    if (this->strikerStage_ == StrikerStage::kRoute)
    {
      const double routeElapsed = this->scenarioTime_ - this->strikerRouteStartTime_;
      const double routeBlend = Clamp(routeElapsed / 2.2, 0.0, 1.0);
      const ignition::math::Vector3d projectedAttacker =
          attackerPose.Pos() + attackerCommand.velocity * (1.15 + 0.20 * routeBlend);
      const double routeLateral =
          pressureSign * (std::abs(this->strikerShadowLateral_) * (1.26 - 0.12 * routeBlend)) +
          0.80 * std::sin(1.25 * routeElapsed + 0.4);
      ignition::math::Vector3d routePoint =
          projectedAttacker + attackerForward * (this->strikerRoutePoint_.X() + 0.95 * SmoothBlend(routeBlend)) +
          attackerRight * routeLateral;
      routePoint.Z() =
          std::max(this->strikerRoutePoint_.Z(), attackerPose.Pos().Z() + 1.1 + 0.18 * std::sin(0.9 * routeElapsed));

      const auto routeDirection = this->NormalizeHorizontal(
          routePoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->striker_.homeYaw));
      if ((routePoint - currentPose.Pos()).Length() < 2.2 || routeElapsed >= 2.8)
      {
        this->TransitionStrikerStage(StrikerStage::kShadow);
      }
      target.position = routePoint;
      target.feedforwardVelocity = attackerCommand.velocity * 0.18 + routeDirection * (this->strikerCruiseSpeed_ * 0.94);
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = this->strikerCruiseSpeed_ * 1.05;
      target.verticalSpeedLimit = 1.8;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 1.6;
      target.rotorBase = 0.60;
      return target;
    }

    if (this->strikerStage_ == StrikerStage::kShadow)
    {
      const double shadowElapsed = this->scenarioTime_ - this->shadowStartTime_;
      const double blend = Clamp(shadowElapsed / this->strikerShadowDuration_, 0.0, 1.0);
      const double corridorCompression = this->wingStage_ == WingStage::kBlock ? 1.0 : 0.0;
      const double trailingOffset =
          this->strikerShadowDistance_ * (1.12 - 0.34 * blend) - 1.05 * corridorCompression;
      const double forwardLead = 0.95 * (1.0 - 0.12 * blend) - 0.12 * corridorCompression;
      const double lateralSweep = 0.85 * std::sin(1.55 * shadowElapsed);
      const double lateralOffset =
          pressureSign *
              (std::abs(this->strikerShadowLateral_) * (1.18 - 0.14 * blend + 0.20 * corridorCompression) -
               (0.40 + 0.85 * corridorCompression) * SmoothBlend(blend)) +
          lateralSweep;
      const double verticalBias =
          0.78 + 0.42 * corridorCompression + 0.26 * std::sin(1.0 * shadowElapsed + 0.5);

      ignition::math::Vector3d aimPoint =
          attackerPose.Pos() + attackerForward * forwardLead - attackerForward * trailingOffset +
          attackerRight * lateralOffset +
          ignition::math::Vector3d(0.0, 0.0, verticalBias);

      const double separation = (attackerPose.Pos() - currentPose.Pos()).Length();
      if (separation < this->safeSeparation_ + 0.8)
      {
        const double biasSign = lateralOffset >= 0.0 ? 1.0 : -1.0;
        aimPoint += attackerRight * biasSign * 0.85;
      }

      if (shadowElapsed >= this->strikerShadowDuration_)
      {
        this->TransitionStrikerStage(StrikerStage::kCommit);
      }

      ignition::math::Vector3d lookaheadPoint =
          attackerPose.Pos() + attackerCommand.velocity * (0.92 + 0.30 * corridorCompression) +
          attackerRight *
              (pressureSign * (1.85 - 0.62 * blend + 0.40 * corridorCompression) +
               0.24 * std::sin(1.45 * shadowElapsed + 0.3));
      auto pursuitDirection = this->NormalizeHorizontal(
          lookaheadPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->striker_.yawState));

      target.position = aimPoint;
      target.feedforwardVelocity =
          attackerCommand.velocity * (0.34 + 0.10 * corridorCompression) + pursuitDirection * this->strikerCruiseSpeed_;
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = this->strikerCruiseSpeed_ * 1.02;
      target.verticalSpeedLimit = 2.4;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.3;
      target.maxYawRate = 1.8;
      target.rotorBase = 0.64;
      return target;
    }

    const double commitElapsed = this->scenarioTime_ - this->commitStartTime_;
    const double separation = (attackerPose.Pos() - currentPose.Pos()).Length();
    const double corridorCompression = this->wingStage_ == WingStage::kBlock ? 1.0 : 0.0;
    const double closeBlend = SmoothBlend(
        Clamp(commitElapsed / std::max(this->forceImpactTime_ * 0.92, 1.0), 0.0, 1.0));
    const double funnelBlend = SmoothBlend(
        Clamp(commitElapsed / std::max(this->forceImpactTime_ * 0.58, 0.8), 0.0, 1.0));
    const double leadTime = Clamp(
        0.46 - 0.22 * closeBlend + separation / std::max(this->attackerCruiseSpeed_ * 12.0, 1.0),
        0.10,
        0.52);
    const double lateralOffset =
        pressureSign * (2.35 * (1.0 - closeBlend)) +
        blockSign * (0.65 * closeBlend) +
        0.18 * std::sin(2.8 * commitElapsed) * (1.0 - 0.60 * closeBlend);
    const double forwardOffset =
        0.90 * (1.0 - funnelBlend) + 0.30 * corridorCompression - 0.10 * closeBlend;
    const double verticalOffset =
        0.26 + 0.34 * (1.0 - closeBlend) + 0.12 * std::sin(2.0 * commitElapsed + 0.4);

    ignition::math::Vector3d aimPoint = attackerPose.Pos() + attackerCommand.velocity * leadTime;
    aimPoint += attackerForward * forwardOffset;
    aimPoint += attackerRight * lateralOffset;
    aimPoint.Z() = attackerPose.Pos().Z() + verticalOffset;
    auto commitDirection = this->NormalizeHorizontal(
        aimPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->striker_.yawState));

    target.position = aimPoint;
    target.feedforwardVelocity =
        attackerCommand.velocity * (0.16 + 0.04 * corridorCompression - 0.05 * closeBlend) +
        commitDirection * (this->strikerTerminalSpeed_ * (0.98 + 0.12 * closeBlend));
    target.preferredYaw = this->HeadingForVector(aimPoint - currentPose.Pos(), currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->strikerTerminalSpeed_ * (0.98 + 0.08 * closeBlend);
    target.verticalSpeedLimit = 2.8;
    target.horizontalAcceleration = 4.8 + 0.7 * closeBlend;
    target.verticalAcceleration = 4.2;
    target.maxYawRate = 2.2;
    target.rotorBase = 0.74;
    return target;
  }

  GuidanceTarget UpdateWingPreImpact(const Command &attackerCommand)
  {
    const auto currentPose = this->wing_.model->WorldPose();
    const auto attackerPose = this->attacker_.model->WorldPose();
    const double attackerYaw = this->HeadingForVector(attackerCommand.velocity, attackerCommand.yaw);
    const auto attackerForward = HorizontalDirectionFromYaw(attackerYaw);
    const auto attackerRight = RightDirection(attackerForward);
    const double blockSign = this->wingBlockLateral_ >= 0.0 ? 1.0 : -1.0;
    const bool strikerDriving =
        this->strikerStage_ == StrikerStage::kShadow || this->strikerStage_ == StrikerStage::kCommit;

    GuidanceTarget target;
    target.preferredYaw = this->wing_.yawState;
    target.horizontalSpeedLimit = this->wingCruiseSpeed_;
    target.verticalSpeedLimit = 2.2;
    target.horizontalAcceleration = 4.0;
    target.verticalAcceleration = 4.0;
    target.maxYawRate = 1.8;
    target.rotorBase = 0.58;

    if (this->wingStage_ == WingStage::kStandby)
    {
      if (this->InterceptorsClearedToLaunch() &&
          this->scenarioTime_ >= this->attackerEntryTime_ + this->interceptorLaunchDelayAfterEntry_ +
                                     this->wingScrambleDelay_)
      {
        this->TransitionWingStage(WingStage::kTakeoff);
      }
      target.position = this->wing_.origin;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = this->wing_.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = 0.8;
      target.horizontalAcceleration = 2.4;
      target.verticalAcceleration = 2.8;
      target.maxYawRate = 0.9;
      target.rotorBase = 0.18;
      return target;
    }

    if (this->wingStage_ == WingStage::kTakeoff)
    {
      const ignition::math::Vector3d targetPosition =
          this->wing_.origin + ignition::math::Vector3d(0.0, 0.0, this->wingTakeoffHeight_);
      const double verticalSpeed = this->wingTakeoffHeight_ / this->wingTakeoffDuration_;
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.08, 0.12))
      {
        this->TransitionWingStage(WingStage::kRoute);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = ignition::math::Vector3d(0.0, 0.0, verticalSpeed);
      target.preferredYaw = this->wing_.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = verticalSpeed * 1.08;
      target.horizontalAcceleration = 2.8;
      target.verticalAcceleration = 3.4;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.66;
      return target;
    }

    if (this->wingStage_ == WingStage::kRoute)
    {
      const double routeElapsed = this->scenarioTime_ - this->wingRouteStartTime_;
      const double routeBlend = Clamp(routeElapsed / 2.4, 0.0, 1.0);
      const ignition::math::Vector3d projectedAttacker =
          attackerPose.Pos() + attackerCommand.velocity * (1.35 + 0.30 * std::sin(0.8 * routeElapsed));
      ignition::math::Vector3d routePoint =
          projectedAttacker + attackerForward * (this->wingRoutePoint_.X() + 1.6 * SmoothBlend(routeBlend)) +
          attackerRight *
              (blockSign * (std::abs(this->wingBlockLateral_) * 0.92 - 0.25 * SmoothBlend(routeBlend)) +
               0.90 * std::cos(1.1 * routeElapsed - 0.2));
      routePoint.Z() = std::max(this->wingRoutePoint_.Z(), attackerPose.Pos().Z() + 0.9);

      const auto routeDirection = this->NormalizeHorizontal(
          routePoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->wing_.homeYaw));
      if ((routePoint - currentPose.Pos()).Length() < 2.4 || routeElapsed >= 3.0)
      {
        this->TransitionWingStage(WingStage::kBlock);
      }
      target.position = routePoint;
      target.feedforwardVelocity = attackerCommand.velocity * 0.08 + routeDirection * (this->wingCruiseSpeed_ * 0.95);
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = this->wingCruiseSpeed_ * 1.06;
      target.verticalSpeedLimit = 1.7;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 1.6;
      target.rotorBase = 0.58;
      return target;
    }

    const double blockElapsed = this->scenarioTime_ - this->wingBlockStartTime_;
    const double pinchBlend = Clamp(blockElapsed / 3.6, 0.0, 1.0);
    const double futureTime = 1.75 + 0.80 * pinchBlend;
    const ignition::math::Vector3d projectedAttacker =
        attackerPose.Pos() + attackerCommand.velocity * futureTime;
    const double gateBlend = strikerDriving ? 1.0 : 0.0;
    double lead = std::abs(this->wingBlockLead_) * (1.10 - 0.10 * pinchBlend) + 1.10 * gateBlend;
    double lateral =
        blockSign *
        (std::abs(this->wingBlockLateral_) * (1.10 - 0.06 * pinchBlend + 0.16 * gateBlend) +
         0.55 * std::sin(1.1 * blockElapsed));
    if (this->strikerStage_ == StrikerStage::kCommit)
    {
      lead *= 0.78;
      lateral *= 1.10;
    }

    ignition::math::Vector3d aimPoint =
        projectedAttacker + attackerForward * lead + attackerRight * lateral +
        ignition::math::Vector3d(0.0, 0.0, this->wingBlockAltitudeOffset_ + 0.36 * std::cos(0.8 * blockElapsed));
    const double attackerSeparation = (attackerPose.Pos() - currentPose.Pos()).Length();
    if (attackerSeparation < this->safeSeparation_ + 1.0)
    {
      const double biasSign = lateral >= 0.0 ? 1.0 : -1.0;
      aimPoint += attackerRight * biasSign * 1.00;
    }

    auto blockDirection = this->NormalizeHorizontal(
        aimPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->wing_.yawState));
    const ignition::math::Vector3d gateHoldPoint =
        projectedAttacker + attackerForward * (0.22 * lead) + attackerRight * (blockSign * 0.95);
    const ignition::math::Vector3d gateDirection = this->NormalizeHorizontal(
        gateHoldPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->wing_.yawState));
    target.position = aimPoint;
    target.feedforwardVelocity =
        attackerCommand.velocity * 0.04 + gateDirection * (0.32 * this->wingCruiseSpeed_) +
        blockDirection * (0.56 * this->wingCruiseSpeed_);
    target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->wingCruiseSpeed_ * 1.02;
    target.verticalSpeedLimit = 2.3;
    target.horizontalAcceleration = 3.7;
    target.verticalAcceleration = 3.2;
    target.maxYawRate = 1.9;
    target.rotorBase = 0.62;
    return target;
  }

  GuidanceTarget UpdateWingRecovery()
  {
    const auto currentPose = this->wing_.model->WorldPose();
    GuidanceTarget target;
    target.preferredYaw = this->wing_.homeYaw;
    target.horizontalSpeedLimit = this->wingCruiseSpeed_;
    target.verticalSpeedLimit = 2.0;
    target.horizontalAcceleration = 3.5;
    target.verticalAcceleration = 3.0;
    target.maxYawRate = 1.6;
    target.rotorBase = 0.52;

    if (this->wingStage_ != WingStage::kReturn &&
        this->wingStage_ != WingStage::kLand &&
        this->wingStage_ != WingStage::kSettled)
    {
      this->TransitionWingStage(WingStage::kReturn);
    }

    if (this->wingStage_ == WingStage::kReturn)
    {
      const ignition::math::Vector3d targetPosition =
          this->wing_.origin + ignition::math::Vector3d(0.0, 0.0, this->wingReturnAltitude_);
      const auto returnDirection =
          this->NormalizeHorizontal(targetPosition - currentPose.Pos(), HorizontalDirectionFromYaw(this->wing_.homeYaw));
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.30, 0.20))
      {
        this->TransitionWingStage(WingStage::kLand);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = returnDirection * (this->wingCruiseSpeed_ * 0.92);
      target.preferredYaw = this->HeadingForVector(targetPosition - currentPose.Pos(), this->wing_.homeYaw);
      target.horizontalSpeedLimit = this->wingCruiseSpeed_ * 1.02;
      target.verticalSpeedLimit = 2.0;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 1.8;
      target.rotorBase = 0.58;
      return target;
    }

    if (this->wingStage_ == WingStage::kLand)
    {
      if (this->ReachedWaypoint(currentPose.Pos(), this->wing_.origin, 0.14, 0.08))
      {
        this->TransitionWingStage(WingStage::kSettled);
      }
      target.position = this->wing_.origin;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = this->wing_.homeYaw;
      target.horizontalSpeedLimit = 0.7;
      target.verticalSpeedLimit = this->wingLandingRate_;
      target.horizontalAcceleration = 2.6;
      target.verticalAcceleration = 2.0;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.42;
      return target;
    }

    target.position = this->wing_.origin;
    target.feedforwardVelocity = ignition::math::Vector3d::Zero;
    target.preferredYaw = this->wing_.homeYaw;
    target.horizontalSpeedLimit = 0.3;
    target.verticalSpeedLimit = 0.4;
    target.horizontalAcceleration = 1.6;
    target.verticalAcceleration = 1.8;
    target.maxYawRate = 0.6;
    target.rotorBase = 0.16;
    return target;
  }

  void TriggerImpact(const Command &attackerCommand, const Command &strikerCommand)
  {
    this->impactTriggered_ = true;
    this->entangledElapsed_ = 0.0;
    this->entangledGrounded_ = false;
    this->entangledCenter_ = 0.5 * (attackerCommand.position + strikerCommand.position);
    this->entangledVelocity_ = attackerCommand.velocity * 0.70 + strikerCommand.velocity * 0.30;
    this->entangledAttackerOffset_ = attackerCommand.position - this->entangledCenter_;
    this->entangledStrikerOffset_ = strikerCommand.position - this->entangledCenter_;

    if (this->entangledVelocity_.Length() < 0.5)
    {
      this->entangledVelocity_ = attackerCommand.velocity;
    }
    if (this->entangledVelocity_.Length() < 0.5)
    {
      this->entangledVelocity_ = ignition::math::Vector3d(4.0, 0.0, 0.0);
    }

    this->entangledVelocity_.Z() =
        std::min(attackerCommand.velocity.Z(), strikerCommand.velocity.Z()) - 0.10;
    this->entangledYaw_ = this->HeadingForVector(this->entangledVelocity_, attackerCommand.yaw);

    this->TransitionAttackerStage(AttackerStage::kEntangled);
    this->TransitionStrikerStage(StrikerStage::kEntangled);
    this->TransitionWingStage(WingStage::kReturn);

    std::cout << "[dual_interceptor_demo] impact at t=" << this->scenarioTime_ << "s"
              << " near (" << this->entangledCenter_.X() << ", " << this->entangledCenter_.Y() << ", "
              << this->entangledCenter_.Z() << ")" << std::endl;
  }

  void UpdateEntangledPair(double dt)
  {
    this->entangledElapsed_ += dt;

    if (!this->entangledGrounded_)
    {
      const double dragScale = std::exp(
          -(this->entangledElapsed_ < this->entangledChaseDuration_ ? this->entangledDrag_ * 0.35 : this->entangledDrag_) *
          dt);
      this->entangledVelocity_.X() *= dragScale;
      this->entangledVelocity_.Y() *= dragScale;

      const double targetSink =
          this->entangledElapsed_ < this->entangledChaseDuration_ ? -0.28 : -this->entangledSinkRate_;
      this->entangledVelocity_.Z() =
          MoveTowards(this->entangledVelocity_.Z(), targetSink, 1.8 * dt);

      const auto forward = HorizontalDirectionFromYaw(this->entangledYaw_);
      if (this->entangledElapsed_ < this->entangledChaseDuration_)
      {
        this->entangledVelocity_.X() += forward.X() * 0.12 * dt;
        this->entangledVelocity_.Y() += forward.Y() * 0.12 * dt;
      }

      this->entangledCenter_ += this->entangledVelocity_ * dt;

      if (std::hypot(this->entangledVelocity_.X(), this->entangledVelocity_.Y()) > 0.08)
      {
        this->entangledYaw_ = this->HeadingForVector(this->entangledVelocity_, this->entangledYaw_);
      }

      if (this->entangledCenter_.Z() <= this->entangledGroundZ_)
      {
        this->entangledCenter_.Z() = this->entangledGroundZ_;
        this->entangledVelocity_ = ignition::math::Vector3d::Zero;
        this->entangledGrounded_ = true;
        this->TransitionAttackerStage(AttackerStage::kDown);
        std::cout << "[dual_interceptor_demo] entangled pair grounded" << std::endl;
      }
    }

    const double collapseBlend = SmoothBlend(Clamp((this->entangledElapsed_ - 0.16) / 0.55, 0.0, 1.0));
    const double tumbleBlend = SmoothBlend(Clamp((this->entangledElapsed_ - 0.08) / 0.40, 0.0, 1.0));
    const double tumbleYaw = WrapAngle(this->entangledYaw_ + 0.18 * std::sin(0.9 * this->entangledElapsed_) * tumbleBlend);
    const double tumbleRoll =
        this->entangledGrounded_ ? 1.05 : tumbleBlend * (0.18 + 0.42 * std::sin(2.6 * this->entangledElapsed_));
    const double tumblePitch =
        this->entangledGrounded_ ? -0.34 : tumbleBlend * (-0.10 + 0.34 * std::cos(2.0 * this->entangledElapsed_));

    const auto forward = HorizontalDirectionFromYaw(tumbleYaw);
    const auto right = RightDirection(forward);
    const double separation = this->entangledGrounded_ ? 0.24 : 0.18 + 0.02 * std::sin(3.2 * this->entangledElapsed_);
    const double attackerLift = this->entangledGrounded_ ? 0.16 : 0.10;
    const double strikerLift = this->entangledGrounded_ ? 0.12 : 0.04;

    const ignition::math::Vector3d attackerCollapsedPosition =
        this->entangledCenter_ + right * separation + ignition::math::Vector3d(0.0, 0.0, attackerLift);
    const ignition::math::Vector3d strikerCollapsedPosition =
        this->entangledCenter_ - right * separation + ignition::math::Vector3d(0.0, 0.0, strikerLift);
    const ignition::math::Vector3d attackerContactPosition =
        this->entangledCenter_ + this->entangledAttackerOffset_;
    const ignition::math::Vector3d strikerContactPosition =
        this->entangledCenter_ + this->entangledStrikerOffset_;
    const ignition::math::Vector3d attackerPosition =
        attackerContactPosition * (1.0 - collapseBlend) + attackerCollapsedPosition * collapseBlend;
    const ignition::math::Vector3d strikerPosition =
        strikerContactPosition * (1.0 - collapseBlend) + strikerCollapsedPosition * collapseBlend;

    const ignition::math::Vector3d angularVelocity =
        this->entangledGrounded_ ? ignition::math::Vector3d(0.0, 0.0, 0.0)
                                 : ignition::math::Vector3d(0.6, 0.9, 0.3) * tumbleBlend;

    this->attacker_.model->SetLinearVel(this->entangledVelocity_);
    this->attacker_.model->SetAngularVel(angularVelocity);
    this->attacker_.model->SetWorldPose(ignition::math::Pose3d(
        attackerPosition, ignition::math::Quaterniond(tumbleRoll, tumblePitch, tumbleYaw + 0.16)));

    this->striker_.model->SetLinearVel(this->entangledVelocity_);
    this->striker_.model->SetAngularVel(angularVelocity);
    this->striker_.model->SetWorldPose(ignition::math::Pose3d(
        strikerPosition, ignition::math::Quaterniond(tumbleRoll + 0.18, tumblePitch - 0.10, tumbleYaw - 0.20)));

    const double rotorThrust =
        this->entangledGrounded_ ? 0.0 : Clamp(0.34 - 0.12 * this->entangledElapsed_, 0.0, 0.34);
    this->AnimateRotors(this->attacker_.rotors, this->attacker_.rotorVisualSpeed, dt, rotorThrust);
    this->AnimateRotors(this->striker_.rotors, this->striker_.rotorVisualSpeed, dt, rotorThrust);
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double dt = (info.simTime - this->lastUpdateTime_).Double();
    if (dt <= 0.0)
    {
      return;
    }
    this->lastUpdateTime_ = info.simTime;

    if (!this->ResolveScenarioAssets())
    {
      return;
    }

    this->scenarioTime_ += dt;

    if (this->impactTriggered_)
    {
      this->UpdateEntangledPair(dt);
      const auto wingGuidance = this->UpdateWingRecovery();
      const auto wingCommand =
          this->TrackGuidance(this->wing_.model, this->wing_.velocityState, this->wing_.yawState, wingGuidance, dt);
      this->ApplyCommand(this->wing_.model, wingCommand, this->wing_.rotors, this->wing_.rotorVisualSpeed, dt);
      return;
    }

    const auto attackerGuidance = this->UpdateAttacker(dt);
    const auto attackerCommand =
        this->TrackGuidance(this->attacker_.model, this->attacker_.velocityState, this->attacker_.yawState,
                            attackerGuidance, dt);

    const auto strikerGuidance = this->UpdateStriker(attackerCommand);
    const auto strikerCommand =
        this->TrackGuidance(this->striker_.model, this->striker_.velocityState, this->striker_.yawState,
                            strikerGuidance, dt);

    const auto wingGuidance = this->UpdateWingPreImpact(attackerCommand);
    const auto wingCommand =
        this->TrackGuidance(this->wing_.model, this->wing_.velocityState, this->wing_.yawState, wingGuidance, dt);

    const double separation = (attackerCommand.position - strikerCommand.position).Length();
    const double horizontalSeparation =
        HorizontalDistance(attackerCommand.position, strikerCommand.position);
    const double verticalSeparation =
        std::abs(attackerCommand.position.Z() - strikerCommand.position.Z());
    ignition::math::Vector3d lineOfSight = attackerCommand.position - strikerCommand.position;
    if (lineOfSight.Length() > 1e-6)
    {
      lineOfSight.Normalize();
    }
    else
    {
      lineOfSight = HorizontalDirectionFromYaw(strikerCommand.yaw);
    }
    const double strikerApproachSpeed = strikerCommand.velocity.Dot(lineOfSight);
    const double attackerTowardStrikerSpeed = std::max(0.0, -attackerCommand.velocity.Dot(lineOfSight));
    const double commitElapsed = this->scenarioTime_ - this->commitStartTime_;
    const double softImpactBlend =
        this->strikerStage_ == StrikerStage::kCommit
            ? SmoothBlend(Clamp((commitElapsed - this->forceImpactTime_) / 0.85, 0.0, 1.0))
            : 0.0;
    const double commitBlend =
        this->strikerStage_ == StrikerStage::kCommit
            ? SmoothBlend(Clamp(commitElapsed / std::max(this->forceImpactTime_, 0.1), 0.0, 1.0))
            : 0.0;
    const double effectiveImpactDistance =
        this->impactDistance_ + 0.20 * commitBlend + 0.36 * softImpactBlend;
    const bool closeEnoughForImpact =
        separation <= effectiveImpactDistance && horizontalSeparation <= effectiveImpactDistance &&
        verticalSeparation <= 0.85;
    const bool strikerOwnsImpact =
        strikerApproachSpeed > 0.75 && strikerApproachSpeed > attackerTowardStrikerSpeed + 0.35;

    if (this->strikerStage_ == StrikerStage::kCommit &&
        this->attackerStage_ == AttackerStage::kAttackRun &&
        closeEnoughForImpact && strikerOwnsImpact)
    {
      this->TriggerImpact(attackerCommand, strikerCommand);
      this->UpdateEntangledPair(dt);

      const auto wingRecoveryGuidance = this->UpdateWingRecovery();
      const auto wingRecoveryCommand = this->TrackGuidance(
          this->wing_.model, this->wing_.velocityState, this->wing_.yawState, wingRecoveryGuidance, dt);
      this->ApplyCommand(
          this->wing_.model, wingRecoveryCommand, this->wing_.rotors, this->wing_.rotorVisualSpeed, dt);
      return;
    }

    this->ApplyCommand(
        this->attacker_.model, attackerCommand, this->attacker_.rotors, this->attacker_.rotorVisualSpeed, dt);
    this->ApplyCommand(
        this->striker_.model, strikerCommand, this->striker_.rotors, this->striker_.rotorVisualSpeed, dt);
    this->ApplyCommand(this->wing_.model, wingCommand, this->wing_.rotors, this->wing_.rotorVisualSpeed, dt);
  }

  VehicleState attacker_;
  VehicleState striker_;
  VehicleState wing_;

  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;
  common::Time lastUpdateTime_;

  std::array<double, 4> rotorDirections_{1.0, 1.0, -1.0, -1.0};

  ignition::math::Vector3d attackerIngressPoint_{-14.0, -5.8, 7.2};
  ignition::math::Vector3d attackTarget_{24.0, 6.0, 6.9};
  ignition::math::Vector3d attackExitPoint_{30.0, 8.0, 6.9};
  ignition::math::Vector3d strikerRoutePoint_{6.0, 6.8, 8.6};
  ignition::math::Vector3d wingRoutePoint_{9.5, -8.4, 8.2};
  ignition::math::Vector3d attackPathDirection_{1.0, 0.0, 0.0};
  ignition::math::Vector3d attackPathRight_{0.0, 1.0, 0.0};

  ignition::math::Vector3d entangledCenter_{0.0, 0.0, 0.0};
  ignition::math::Vector3d entangledVelocity_{0.0, 0.0, 0.0};
  ignition::math::Vector3d entangledAttackerOffset_{0.0, 0.0, 0.0};
  ignition::math::Vector3d entangledStrikerOffset_{0.0, 0.0, 0.0};

  double attackerStartupDelay_{0.5};
  double attackerTakeoffHeight_{7.2};
  double attackerTakeoffDuration_{2.7};
  double attackerCruiseSpeed_{6.45};
  double attackerPostTargetMargin_{11.0};
  double attackWaveAmplitude_{7.4};
  double attackWaveCycles_{5.2};
  double attackVerticalAmplitude_{2.0};
  double attackVerticalCycles_{3.2};
  double attackDetectionProgress_{0.05};
  double interceptorLaunchDelayAfterEntry_{1.5};
  double attackRunDistance_{0.0};
  double attackRunLength_{1.0};

  double strikerScrambleDelay_{0.0};
  double strikerTakeoffHeight_{8.3};
  double strikerTakeoffDuration_{1.6};
  double strikerCruiseSpeed_{5.55};
  double strikerTerminalSpeed_{6.18};
  double strikerShadowDuration_{3.4};
  double strikerShadowDistance_{6.2};
  double strikerShadowLateral_{5.1};
  double forceImpactTime_{2.7};

  double wingScrambleDelay_{0.0};
  double wingTakeoffHeight_{7.8};
  double wingTakeoffDuration_{1.9};
  double wingCruiseSpeed_{5.45};
  double wingBlockLead_{10.4};
  double wingBlockLateral_{-7.0};
  double wingBlockAltitudeOffset_{0.9};
  double wingReturnAltitude_{6.2};
  double wingLandingRate_{1.0};

  double safeSeparation_{1.25};
  double impactDistance_{0.74};
  double entangledChaseDuration_{3.2};
  double entangledSinkRate_{3.2};
  double entangledDrag_{0.22};
  double entangledGroundZ_{0.18};

  double scenarioTime_{0.0};
  double attackerEntryTime_{0.0};
  double detectionTime_{0.0};
  double strikerRouteStartTime_{0.0};
  double shadowStartTime_{0.0};
  double commitStartTime_{0.0};
  double wingRouteStartTime_{0.0};
  double wingBlockStartTime_{0.0};
  double entangledElapsed_{0.0};
  double entangledYaw_{0.0};

  bool targetDetected_{false};
  bool impactTriggered_{false};
  bool entangledGrounded_{false};
  bool attackPathReady_{false};
  bool attackerEnteredScene_{false};
  bool scenarioReadyLogged_{false};

  AttackerStage attackerStage_{AttackerStage::kHold};
  StrikerStage strikerStage_{StrikerStage::kStandby};
  WingStage wingStage_{WingStage::kStandby};
};

GZ_REGISTER_MODEL_PLUGIN(DualInterceptorPlugin)
}  // namespace gazebo
