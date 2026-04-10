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
class TripleInterceptorPlugin : public ModelPlugin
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

    this->escort_.label = "escort";
    this->escort_.vehicle.modelName = readString("escort_model", "escort_interceptor_drone");

    this->pincer_.label = "pincer";
    this->pincer_.vehicle.modelName = readString("pincer_model", "pincer_interceptor_drone");

    this->attackerStartupDelay_ = std::max(readDouble("attacker_startup_delay", 0.5), 0.0);
    this->attackerTakeoffHeight_ = std::max(readDouble("attacker_takeoff_height", 7.4), 1.0);
    this->attackerTakeoffDuration_ = std::max(readDouble("attacker_takeoff_duration", 2.5), 0.5);
    this->attackerCruiseSpeed_ = std::max(readDouble("attacker_cruise_speed", 6.95), 1.0);
    this->attackerPostTargetMargin_ = std::max(readDouble("attacker_post_target_margin", 12.0), 1.0);
    this->attackWaveAmplitude_ = std::max(readDouble("attack_wave_amplitude", 7.8), 0.0);
    this->attackWaveCycles_ = std::max(readDouble("attack_wave_cycles", 5.6), 0.0);
    this->attackVerticalAmplitude_ = std::max(readDouble("attack_vertical_amplitude", 2.1), 0.0);
    this->attackVerticalCycles_ = std::max(readDouble("attack_vertical_cycles", 3.3), 0.0);
    this->attackDetectionProgress_ = Clamp(readDouble("attack_detection_progress", 0.05), 0.02, 0.95);
    this->interceptorLaunchDelayAfterEntry_ =
        std::max(readDouble("interceptor_launch_delay_after_entry", 1.3), 0.0);

    this->attackerIngressPoint_.X() = readDouble("attacker_ingress_x", -14.0);
    this->attackerIngressPoint_.Y() = readDouble("attacker_ingress_y", -4.8);
    this->attackerIngressPoint_.Z() = readDouble("attacker_ingress_z", 7.3);

    this->attackTarget_.X() = readDouble("attack_target_x", 24.0);
    this->attackTarget_.Y() = readDouble("attack_target_y", 5.2);
    this->attackTarget_.Z() = readDouble("attack_target_z", 6.9);

    this->strikerScrambleDelay_ = std::max(readDouble("striker_scramble_delay", 0.35), 0.0);
    this->strikerTakeoffHeight_ = std::max(readDouble("striker_takeoff_height", 8.5), 1.0);
    this->strikerTakeoffDuration_ = std::max(readDouble("striker_takeoff_duration", 1.7), 0.5);
    this->strikerCruiseSpeed_ = std::max(readDouble("striker_cruise_speed", 5.70), 1.0);
    this->strikerTerminalSpeed_ = std::max(readDouble("striker_terminal_speed", 6.35), 1.0);
    this->strikerShadowDuration_ = std::max(readDouble("striker_shadow_duration", 3.7), 0.5);
    this->strikerShadowDistance_ = std::max(readDouble("striker_shadow_distance", 5.7), 0.3);
    this->strikerShadowLateral_ = readDouble("striker_shadow_lateral", 2.1);
    this->forceImpactTime_ = std::max(readDouble("force_impact_time", 2.7), 0.5);

    this->strikerRoutePoint_.X() = readDouble("striker_route_x", 5.2);
    this->strikerRoutePoint_.Y() = readDouble("striker_route_y", 1.8);
    this->strikerRoutePoint_.Z() = readDouble("striker_route_z", 8.6);

    this->escort_.scrambleDelay = std::max(readDouble("escort_scramble_delay", 0.0), 0.0);
    this->escort_.takeoffHeight = std::max(readDouble("escort_takeoff_height", 8.0), 1.0);
    this->escort_.takeoffDuration = std::max(readDouble("escort_takeoff_duration", 1.9), 0.5);
    this->escort_.cruiseSpeed = std::max(readDouble("escort_cruise_speed", 5.35), 1.0);
    this->escort_.routePoint.X() = readDouble("escort_route_x", 9.7);
    this->escort_.routePoint.Y() = readDouble("escort_route_y", 8.8);
    this->escort_.routePoint.Z() = readDouble("escort_route_z", 8.4);
    this->escort_.blockLead = readDouble("escort_block_lead", 8.8);
    this->escort_.blockLateral = readDouble("escort_block_lateral", 6.9);
    this->escort_.blockAltitudeOffset = readDouble("escort_block_altitude_offset", 1.0);
    this->escort_.returnAltitude = std::max(readDouble("escort_return_altitude", 6.4), 1.0);
    this->escort_.landingRate = std::max(readDouble("escort_landing_rate", 1.0), 0.2);

    this->pincer_.scrambleDelay = std::max(readDouble("pincer_scramble_delay", 0.18), 0.0);
    this->pincer_.takeoffHeight = std::max(readDouble("pincer_takeoff_height", 7.9), 1.0);
    this->pincer_.takeoffDuration = std::max(readDouble("pincer_takeoff_duration", 1.9), 0.5);
    this->pincer_.cruiseSpeed = std::max(readDouble("pincer_cruise_speed", 5.30), 1.0);
    this->pincer_.routePoint.X() = readDouble("pincer_route_x", 9.3);
    this->pincer_.routePoint.Y() = readDouble("pincer_route_y", -8.9);
    this->pincer_.routePoint.Z() = readDouble("pincer_route_z", 8.0);
    this->pincer_.blockLead = readDouble("pincer_block_lead", 8.4);
    this->pincer_.blockLateral = readDouble("pincer_block_lateral", -6.8);
    this->pincer_.blockAltitudeOffset = readDouble("pincer_block_altitude_offset", 0.7);
    this->pincer_.returnAltitude = std::max(readDouble("pincer_return_altitude", 6.1), 1.0);
    this->pincer_.landingRate = std::max(readDouble("pincer_landing_rate", 1.0), 0.2);

    this->safeSeparation_ = std::max(readDouble("safe_separation", 1.2), 0.3);
    this->impactDistance_ = std::max(readDouble("impact_distance", 0.78), 0.15);
    this->entangledChaseDuration_ = std::max(readDouble("entangled_chase_duration", 3.3), 0.4);
    this->entangledSinkRate_ = std::max(readDouble("entangled_sink_rate", 3.2), 0.2);
    this->entangledDrag_ = std::max(readDouble("entangled_drag", 0.22), 0.0);
    this->entangledGroundZ_ = std::max(readDouble("entangled_ground_z", 0.18), 0.0);

    this->InitializeVehicle(this->striker_, this->striker_.model);

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&TripleInterceptorPlugin::OnUpdate, this, std::placeholders::_1));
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

  enum class SupportStage
  {
    kStandby,
    kTakeoff,
    kRoute,
    kBlock,
    kReturn,
    kLand,
    kSettled,
  };

  struct SupportControl
  {
    std::string label;
    VehicleState vehicle;
    SupportStage stage{SupportStage::kStandby};
    double scrambleDelay{0.0};
    double takeoffHeight{7.8};
    double takeoffDuration{1.8};
    double cruiseSpeed{5.3};
    ignition::math::Vector3d routePoint{9.0, 0.0, 8.0};
    double blockLead{8.0};
    double blockLateral{0.0};
    double blockAltitudeOffset{0.8};
    double returnAltitude{6.2};
    double landingRate{1.0};
    double routeStartTime{0.0};
    double blockStartTime{0.0};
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

  bool SupportPressing(const SupportControl &support) const
  {
    return support.stage != SupportStage::kStandby &&
           support.stage != SupportStage::kReturn &&
           support.stage != SupportStage::kLand &&
           support.stage != SupportStage::kSettled;
  }

  double SupportCompression() const
  {
    double blockers = 0.0;
    if (this->escort_.stage == SupportStage::kBlock)
    {
      blockers += 1.0;
    }
    if (this->pincer_.stage == SupportStage::kBlock)
    {
      blockers += 1.0;
    }
    return blockers * 0.5;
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

  static const char *SupportStageName(SupportStage stage)
  {
    switch (stage)
    {
      case SupportStage::kStandby:
        return "standby";
      case SupportStage::kTakeoff:
        return "takeoff";
      case SupportStage::kRoute:
        return "route";
      case SupportStage::kBlock:
        return "block";
      case SupportStage::kReturn:
        return "return";
      case SupportStage::kLand:
        return "land";
      case SupportStage::kSettled:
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
    if (!this->ResolveVehicle(this->escort_.vehicle))
    {
      return false;
    }
    if (!this->ResolveVehicle(this->pincer_.vehicle))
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
      std::cout << "[triple_interceptor_demo] attacker locked: " << this->attacker_.modelName << std::endl;
      std::cout << "[triple_interceptor_demo] escort locked: " << this->escort_.vehicle.modelName << std::endl;
      std::cout << "[triple_interceptor_demo] pincer locked: " << this->pincer_.vehicle.modelName << std::endl;
      std::cout << "[triple_interceptor_demo] attacker -> " << AttackerStageName(this->attackerStage_) << std::endl;
      std::cout << "[triple_interceptor_demo] striker -> " << StrikerStageName(this->strikerStage_) << std::endl;
      std::cout << "[triple_interceptor_demo] escort -> " << SupportStageName(this->escort_.stage) << std::endl;
      std::cout << "[triple_interceptor_demo] pincer -> " << SupportStageName(this->pincer_.stage) << std::endl;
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
    std::cout << "[triple_interceptor_demo] defense radar locked fast attacker" << std::endl;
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
    std::cout << "[triple_interceptor_demo] attacker -> " << AttackerStageName(stage)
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
    std::cout << "[triple_interceptor_demo] striker -> " << StrikerStageName(stage)
              << " @ t=" << this->scenarioTime_ << "s" << std::endl;
  }

  void TransitionSupportStage(SupportControl &support, SupportStage stage)
  {
    if (support.stage == stage)
    {
      return;
    }
    support.stage = stage;
    if (stage == SupportStage::kRoute)
    {
      support.routeStartTime = this->scenarioTime_;
    }
    if (stage == SupportStage::kBlock)
    {
      support.blockStartTime = this->scenarioTime_;
    }
    std::cout << "[triple_interceptor_demo] " << support.label << " -> " << SupportStageName(stage)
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
        ignition::math::Vector3d(0.0, 0.0, 0.92 * this->attackVerticalAmplitude_ + 0.35);
    const ignition::math::Vector3d p2 =
        p0 + this->attackPathDirection_ * (0.42 * this->attackRunLength_) -
        this->attackPathRight_ * (1.26 * this->attackWaveAmplitude_ + 1.2) +
        ignition::math::Vector3d(0.0, 0.0, -0.75 * this->attackVerticalAmplitude_ - 0.25);
    const ignition::math::Vector3d p3 =
        p0 + this->attackPathDirection_ * (0.68 * this->attackRunLength_) +
        this->attackPathRight_ * (0.78 * this->attackWaveAmplitude_ + 1.0) +
        ignition::math::Vector3d(0.0, 0.0, 0.50 * this->attackVerticalAmplitude_ + 0.18);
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
    const auto escortPose =
        this->escort_.vehicle.model ? this->escort_.vehicle.model->WorldPose() : ignition::math::Pose3d();
    const auto pincerPose =
        this->pincer_.vehicle.model ? this->pincer_.vehicle.model->WorldPose() : ignition::math::Pose3d();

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
    ignition::math::Vector3d lookaheadPoint = this->AttackRunPoint(this->attackRunDistance_ + 4.6);
    const double attackProgress = Clamp(this->attackRunDistance_ / this->attackRunLength_, 0.0, 1.0);
    if (!this->targetDetected_ && attackProgress >= this->attackDetectionProgress_)
    {
      this->TriggerDetection();
    }

    const double evasiveClock = std::max(this->scenarioTime_ - this->attackerEntryTime_, 0.0);
    const bool strikerPressing =
        this->strikerStage_ != StrikerStage::kStandby && this->strikerStage_ != StrikerStage::kEntangled;
    const bool escortPressing = this->SupportPressing(this->escort_);
    const bool pincerPressing = this->SupportPressing(this->pincer_);

    const double strikerDistance =
        strikerPressing ? (strikerPose.Pos() - currentPose.Pos()).Length() : 1e9;
    const double escortDistance =
        escortPressing ? (escortPose.Pos() - currentPose.Pos()).Length() : 1e9;
    const double pincerDistance =
        pincerPressing ? (pincerPose.Pos() - currentPose.Pos()).Length() : 1e9;

    const double strikerThreat = ThreatWeight(strikerDistance, 6.0, 30.0);
    const double escortThreat = ThreatWeight(escortDistance, 6.0, 34.0);
    const double pincerThreat = ThreatWeight(pincerDistance, 6.0, 34.0);
    const double pinchThreat = std::min(escortThreat, pincerThreat);
    const double combinedThreat =
        Clamp(0.46 * strikerThreat + 0.58 * escortThreat + 0.58 * pincerThreat, 0.0, 1.9);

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
        signedThreatBias(strikerPose.Pos(), strikerThreat) +
        0.90 * signedThreatBias(escortPose.Pos(), escortThreat) +
        0.90 * signedThreatBias(pincerPose.Pos(), pincerThreat);

    const double lateralFreedom = Clamp(1.0 - 0.34 * pinchThreat, 0.44, 1.0);
    const double weave =
        std::sin(1.55 * evasiveClock + 0.55) + 0.55 * std::sin(4.20 * evasiveClock - 0.35) +
        0.22 * std::cos(7.0 * evasiveClock + 0.18);
    const double snapJink =
        std::sin(2.0 * kPi * (this->attackWaveCycles_ + 2.2) * attackProgress + 0.7);
    const double lateralEvasion =
        lateralFreedom *
        ((0.75 + 2.10 * combinedThreat) * weave + 1.10 * escapeBias + 0.90 * combinedThreat * snapJink);
    const double verticalEvasion =
        (0.34 + 0.92 * combinedThreat + 0.16 * pinchThreat) * std::sin(3.05 * evasiveClock + 0.85) +
        0.34 * std::cos(5.35 * evasiveClock - 0.15);

    targetPoint += this->attackPathRight_ * lateralEvasion;
    targetPoint.Z() += verticalEvasion;
    lookaheadPoint += this->attackPathRight_ * (0.70 * lateralEvasion + 0.50 * escapeBias);
    lookaheadPoint.Z() += 0.62 * verticalEvasion;
    targetPoint.Z() = Clamp(targetPoint.Z(), 5.2, 10.1);
    lookaheadPoint.Z() = Clamp(lookaheadPoint.Z(), 5.1, 10.3);

    auto runDirection =
        this->NormalizeHorizontal(lookaheadPoint - targetPoint, HorizontalDirectionFromYaw(this->attacker_.yawState));
    target.position = targetPoint;
    target.feedforwardVelocity = runDirection * this->attackerCruiseSpeed_;
    target.feedforwardVelocity.Z() = Clamp((lookaheadPoint.Z() - targetPoint.Z()) * 0.90, -1.0, 1.0);
    target.preferredYaw = this->HeadingForVector(runDirection, currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->attackerCruiseSpeed_ * 1.08;
    target.verticalSpeedLimit = 1.8;
    target.horizontalAcceleration = 3.2;
    target.verticalAcceleration = 2.5;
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
    const double corridorCompression = this->SupportCompression();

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
      const double routeBlend = Clamp(routeElapsed / 2.1, 0.0, 1.0);
      ignition::math::Vector3d routePoint =
          attackerPose.Pos() + attackerForward * (this->strikerRoutePoint_.X() + 0.65 * std::sin(0.9 * routeElapsed) +
                                                  1.05 * SmoothBlend(routeBlend)) +
          attackerRight * (this->strikerRoutePoint_.Y() + 0.55 * std::sin(1.35 * routeElapsed + 0.4));
      routePoint.Z() = std::max(this->strikerRoutePoint_.Z(), attackerPose.Pos().Z() + 1.0);

      const auto routeDirection = this->NormalizeHorizontal(
          routePoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->striker_.homeYaw));
      if ((routePoint - currentPose.Pos()).Length() < 2.2 || routeElapsed >= 2.8)
      {
        this->TransitionStrikerStage(StrikerStage::kShadow);
      }
      target.position = routePoint;
      target.feedforwardVelocity = attackerCommand.velocity * 0.20 + routeDirection * (this->strikerCruiseSpeed_ * 0.96);
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = this->strikerCruiseSpeed_ * 1.05;
      target.verticalSpeedLimit = 1.9;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.1;
      target.maxYawRate = 1.7;
      target.rotorBase = 0.60;
      return target;
    }

    if (this->strikerStage_ == StrikerStage::kShadow)
    {
      const double shadowElapsed = this->scenarioTime_ - this->shadowStartTime_;
      const double blend = Clamp(shadowElapsed / this->strikerShadowDuration_, 0.0, 1.0);
      const double trailingOffset =
          this->strikerShadowDistance_ * (1.0 - 0.34 * blend) - 1.45 * corridorCompression;
      const double forwardLead = 1.25 * (1.0 - 0.20 * blend) + 0.40 * corridorCompression;
      const double lateralSweep = 0.45 * std::sin(1.50 * shadowElapsed + 0.2);
      const double lateralOffset =
          this->strikerShadowLateral_ * (0.96 - 0.24 * blend - 0.18 * corridorCompression) + lateralSweep;
      const double verticalBias =
          0.52 + 0.42 * corridorCompression + 0.20 * std::sin(1.0 * shadowElapsed + 0.5);

      ignition::math::Vector3d aimPoint =
          attackerPose.Pos() + attackerForward * (forwardLead - trailingOffset) + attackerRight * lateralOffset +
          ignition::math::Vector3d(0.0, 0.0, verticalBias);

      const double separation = (attackerPose.Pos() - currentPose.Pos()).Length();
      if (separation < this->safeSeparation_ + 0.8)
      {
        const double biasSign = lateralOffset >= 0.0 ? 1.0 : -1.0;
        aimPoint += attackerRight * biasSign * 0.70;
      }

      if (shadowElapsed >= this->strikerShadowDuration_)
      {
        this->TransitionStrikerStage(StrikerStage::kCommit);
      }

      ignition::math::Vector3d lookaheadPoint =
          attackerPose.Pos() + attackerCommand.velocity * (1.10 + 0.55 * corridorCompression) +
          attackerRight * (0.32 * std::sin(1.45 * shadowElapsed + 0.3) +
                           0.28 * corridorCompression * (this->strikerShadowLateral_ >= 0.0 ? 1.0 : -1.0));
      auto pursuitDirection = this->NormalizeHorizontal(
          lookaheadPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->striker_.yawState));

      target.position = aimPoint;
      target.feedforwardVelocity =
          attackerCommand.velocity * (0.32 + 0.12 * corridorCompression) + pursuitDirection * this->strikerCruiseSpeed_;
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = this->strikerCruiseSpeed_ * 1.02;
      target.verticalSpeedLimit = 2.4;
      target.horizontalAcceleration = 3.9;
      target.verticalAcceleration = 3.4;
      target.maxYawRate = 1.9;
      target.rotorBase = 0.64;
      return target;
    }

    const double commitElapsed = this->scenarioTime_ - this->commitStartTime_;
    const double separation = (attackerPose.Pos() - currentPose.Pos()).Length();
    const double closeBlend = SmoothBlend(
        Clamp(commitElapsed / std::max(this->forceImpactTime_ * 0.92, 1.0), 0.0, 1.0));
    const double funnelBlend = SmoothBlend(
        Clamp(commitElapsed / std::max(this->forceImpactTime_ * 0.58, 0.8), 0.0, 1.0));
    const double leadTime = Clamp(
        0.42 - 0.20 * closeBlend + separation / std::max(this->attackerCruiseSpeed_ * 12.0, 1.0),
        0.08,
        0.48);
    const double lateralSign = this->strikerShadowLateral_ >= 0.0 ? 1.0 : -1.0;
    const double lateralOffset =
        lateralSign *
        ((0.92 + 0.60 * corridorCompression) * (1.0 - closeBlend) +
         0.15 * std::sin(3.0 * commitElapsed) * (1.0 - 0.55 * closeBlend));
    const double forwardOffset =
        0.90 * (1.0 - funnelBlend) + 0.52 * corridorCompression - 0.14 * closeBlend;
    const double verticalOffset =
        0.20 + 0.30 * (1.0 - closeBlend) + 0.10 * std::sin(2.0 * commitElapsed + 0.4);

    ignition::math::Vector3d aimPoint = attackerPose.Pos() + attackerCommand.velocity * leadTime;
    aimPoint += attackerForward * forwardOffset;
    aimPoint += attackerRight * lateralOffset;
    aimPoint.Z() = attackerPose.Pos().Z() + verticalOffset;
    auto commitDirection = this->NormalizeHorizontal(
        aimPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->striker_.yawState));

    target.position = aimPoint;
    target.feedforwardVelocity =
        attackerCommand.velocity * (0.26 + 0.08 * corridorCompression - 0.08 * closeBlend) +
        commitDirection * (this->strikerTerminalSpeed_ * (0.98 + 0.08 * closeBlend));
    target.preferredYaw = this->HeadingForVector(aimPoint - currentPose.Pos(), currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->strikerTerminalSpeed_ * (0.98 + 0.08 * closeBlend);
    target.verticalSpeedLimit = 2.8;
    target.horizontalAcceleration = 4.8 + 0.7 * closeBlend;
    target.verticalAcceleration = 4.2;
    target.maxYawRate = 2.2;
    target.rotorBase = 0.74;
    return target;
  }

  GuidanceTarget UpdateSupportPreImpact(SupportControl &support,
                                        const SupportControl &otherSupport,
                                        const Command &attackerCommand,
                                        double phaseOffset)
  {
    const auto currentPose = support.vehicle.model->WorldPose();
    const auto attackerPose = this->attacker_.model->WorldPose();
    const double attackerYaw = this->HeadingForVector(attackerCommand.velocity, attackerCommand.yaw);
    const auto attackerForward = HorizontalDirectionFromYaw(attackerYaw);
    const auto attackerRight = RightDirection(attackerForward);

    GuidanceTarget target;
    target.preferredYaw = support.vehicle.yawState;
    target.horizontalSpeedLimit = support.cruiseSpeed;
    target.verticalSpeedLimit = 2.2;
    target.horizontalAcceleration = 4.0;
    target.verticalAcceleration = 4.0;
    target.maxYawRate = 1.8;
    target.rotorBase = 0.58;

    if (support.stage == SupportStage::kStandby)
    {
      if (this->InterceptorsClearedToLaunch() &&
          this->scenarioTime_ >= this->attackerEntryTime_ + this->interceptorLaunchDelayAfterEntry_ +
                                     support.scrambleDelay)
      {
        this->TransitionSupportStage(support, SupportStage::kTakeoff);
      }
      target.position = support.vehicle.origin;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = support.vehicle.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = 0.8;
      target.horizontalAcceleration = 2.4;
      target.verticalAcceleration = 2.8;
      target.maxYawRate = 0.9;
      target.rotorBase = 0.18;
      return target;
    }

    if (support.stage == SupportStage::kTakeoff)
    {
      const ignition::math::Vector3d targetPosition =
          support.vehicle.origin + ignition::math::Vector3d(0.0, 0.0, support.takeoffHeight);
      const double verticalSpeed = support.takeoffHeight / support.takeoffDuration;
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.08, 0.12))
      {
        this->TransitionSupportStage(support, SupportStage::kRoute);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = ignition::math::Vector3d(0.0, 0.0, verticalSpeed);
      target.preferredYaw = support.vehicle.homeYaw;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = verticalSpeed * 1.08;
      target.horizontalAcceleration = 2.8;
      target.verticalAcceleration = 3.4;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.66;
      return target;
    }

    if (support.stage == SupportStage::kRoute)
    {
      const double routeElapsed = this->scenarioTime_ - support.routeStartTime;
      const double routeBlend = Clamp(routeElapsed / 2.4, 0.0, 1.0);
      const ignition::math::Vector3d projectedAttacker =
          attackerPose.Pos() + attackerCommand.velocity * (1.12 + 0.20 * std::sin(0.8 * routeElapsed + phaseOffset));
      ignition::math::Vector3d routePoint =
          projectedAttacker + attackerForward * (support.routePoint.X() - 1.00 * SmoothBlend(routeBlend)) +
          attackerRight * (support.routePoint.Y() + 0.65 * std::cos(1.1 * routeElapsed + phaseOffset));
      routePoint.Z() = std::max(support.routePoint.Z(), attackerPose.Pos().Z() + 0.7);

      const auto routeDirection = this->NormalizeHorizontal(
          routePoint - currentPose.Pos(), HorizontalDirectionFromYaw(support.vehicle.homeYaw));
      if ((routePoint - currentPose.Pos()).Length() < 2.4 || routeElapsed >= 3.0)
      {
        this->TransitionSupportStage(support, SupportStage::kBlock);
      }
      target.position = routePoint;
      target.feedforwardVelocity = attackerCommand.velocity * 0.15 + routeDirection * (support.cruiseSpeed * 0.96);
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = support.cruiseSpeed * 1.05;
      target.verticalSpeedLimit = 1.8;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 1.6;
      target.rotorBase = 0.58;
      return target;
    }

    const double blockElapsed = this->scenarioTime_ - support.blockStartTime;
    const double pinchBlend = Clamp(blockElapsed / 3.4, 0.0, 1.0);
    const double futureTime = 1.28 + 0.50 * pinchBlend;
    const ignition::math::Vector3d projectedAttacker =
        attackerPose.Pos() + attackerCommand.velocity * futureTime;

    double lead = support.blockLead * (1.0 - 0.15 * pinchBlend);
    double lateral =
        support.blockLateral * (1.0 - 0.10 * pinchBlend) + 0.40 * std::sin(1.05 * blockElapsed + phaseOffset);
    if (this->strikerStage_ == StrikerStage::kCommit)
    {
      lead *= 0.56;
      lateral *= 0.96;
    }

    ignition::math::Vector3d aimPoint =
        projectedAttacker + attackerForward * lead + attackerRight * lateral +
        ignition::math::Vector3d(0.0, 0.0, support.blockAltitudeOffset + 0.32 * std::cos(0.82 * blockElapsed));

    const double attackerSeparation = (attackerPose.Pos() - currentPose.Pos()).Length();
    if (attackerSeparation < this->safeSeparation_ + 1.0)
    {
      const double biasSign = lateral >= 0.0 ? 1.0 : -1.0;
      aimPoint += attackerRight * biasSign * 0.95;
    }

    if (otherSupport.vehicle.model)
    {
      const auto otherPose = otherSupport.vehicle.model->WorldPose();
      const double supportSeparation = HorizontalDistance(otherPose.Pos(), currentPose.Pos());
      if (supportSeparation < 2.8)
      {
        const double ownSign = support.blockLateral >= 0.0 ? 1.0 : -1.0;
        aimPoint += attackerRight * ownSign * (2.8 - supportSeparation) * 0.35;
      }
    }

    auto blockDirection = this->NormalizeHorizontal(
        aimPoint - currentPose.Pos(), HorizontalDirectionFromYaw(support.vehicle.yawState));
    const ignition::math::Vector3d gateDirection = this->NormalizeHorizontal(
        projectedAttacker - currentPose.Pos(), HorizontalDirectionFromYaw(support.vehicle.yawState));
    target.position = aimPoint;
    target.feedforwardVelocity =
        attackerCommand.velocity * 0.12 + gateDirection * (0.24 * support.cruiseSpeed) +
        blockDirection * (0.76 * support.cruiseSpeed);
    target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = support.cruiseSpeed * 1.02;
    target.verticalSpeedLimit = 2.3;
    target.horizontalAcceleration = 3.7;
    target.verticalAcceleration = 3.2;
    target.maxYawRate = 1.9;
    target.rotorBase = 0.62;
    return target;
  }

  GuidanceTarget UpdateSupportRecovery(SupportControl &support)
  {
    const auto currentPose = support.vehicle.model->WorldPose();
    GuidanceTarget target;
    target.preferredYaw = support.vehicle.homeYaw;
    target.horizontalSpeedLimit = support.cruiseSpeed;
    target.verticalSpeedLimit = 2.0;
    target.horizontalAcceleration = 3.5;
    target.verticalAcceleration = 3.0;
    target.maxYawRate = 1.6;
    target.rotorBase = 0.52;

    if (support.stage != SupportStage::kReturn &&
        support.stage != SupportStage::kLand &&
        support.stage != SupportStage::kSettled)
    {
      this->TransitionSupportStage(support, SupportStage::kReturn);
    }

    if (support.stage == SupportStage::kReturn)
    {
      const ignition::math::Vector3d targetPosition =
          support.vehicle.origin + ignition::math::Vector3d(0.0, 0.0, support.returnAltitude);
      const auto returnDirection = this->NormalizeHorizontal(
          targetPosition - currentPose.Pos(), HorizontalDirectionFromYaw(support.vehicle.homeYaw));
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.30, 0.20))
      {
        this->TransitionSupportStage(support, SupportStage::kLand);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = returnDirection * (support.cruiseSpeed * 0.92);
      target.preferredYaw = this->HeadingForVector(targetPosition - currentPose.Pos(), support.vehicle.homeYaw);
      target.horizontalSpeedLimit = support.cruiseSpeed * 1.02;
      target.verticalSpeedLimit = 2.0;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 1.8;
      target.rotorBase = 0.58;
      return target;
    }

    if (support.stage == SupportStage::kLand)
    {
      if (this->ReachedWaypoint(currentPose.Pos(), support.vehicle.origin, 0.14, 0.08))
      {
        this->TransitionSupportStage(support, SupportStage::kSettled);
      }
      target.position = support.vehicle.origin;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = support.vehicle.homeYaw;
      target.horizontalSpeedLimit = 0.7;
      target.verticalSpeedLimit = support.landingRate;
      target.horizontalAcceleration = 2.6;
      target.verticalAcceleration = 2.0;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.42;
      return target;
    }

    target.position = support.vehicle.origin;
    target.feedforwardVelocity = ignition::math::Vector3d::Zero;
    target.preferredYaw = support.vehicle.homeYaw;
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
    this->TransitionSupportStage(this->escort_, SupportStage::kReturn);
    this->TransitionSupportStage(this->pincer_, SupportStage::kReturn);

    std::cout << "[triple_interceptor_demo] impact at t=" << this->scenarioTime_ << "s"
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
        std::cout << "[triple_interceptor_demo] entangled pair grounded" << std::endl;
      }
    }

    const double tumbleYaw = WrapAngle(this->entangledYaw_ + 0.18 * std::sin(0.9 * this->entangledElapsed_));
    const double tumbleRoll =
        this->entangledGrounded_ ? 1.05 : 0.18 + 0.42 * std::sin(2.6 * this->entangledElapsed_);
    const double tumblePitch =
        this->entangledGrounded_ ? -0.34 : -0.10 + 0.34 * std::cos(2.0 * this->entangledElapsed_);

    const auto forward = HorizontalDirectionFromYaw(tumbleYaw);
    const auto right = RightDirection(forward);
    const double separation = this->entangledGrounded_ ? 0.24 : 0.18 + 0.02 * std::sin(3.2 * this->entangledElapsed_);
    const double attackerLift = this->entangledGrounded_ ? 0.16 : 0.10;
    const double strikerLift = this->entangledGrounded_ ? 0.12 : 0.04;

    const ignition::math::Vector3d attackerPosition =
        this->entangledCenter_ + right * separation + ignition::math::Vector3d(0.0, 0.0, attackerLift);
    const ignition::math::Vector3d strikerPosition =
        this->entangledCenter_ - right * separation + ignition::math::Vector3d(0.0, 0.0, strikerLift);

    const ignition::math::Vector3d angularVelocity =
        this->entangledGrounded_ ? ignition::math::Vector3d(0.0, 0.0, 0.0)
                                 : ignition::math::Vector3d(0.6, 0.9, 0.3);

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

      const auto escortGuidance = this->UpdateSupportRecovery(this->escort_);
      const auto escortCommand = this->TrackGuidance(
          this->escort_.vehicle.model,
          this->escort_.vehicle.velocityState,
          this->escort_.vehicle.yawState,
          escortGuidance,
          dt);

      const auto pincerGuidance = this->UpdateSupportRecovery(this->pincer_);
      const auto pincerCommand = this->TrackGuidance(
          this->pincer_.vehicle.model,
          this->pincer_.vehicle.velocityState,
          this->pincer_.vehicle.yawState,
          pincerGuidance,
          dt);

      this->ApplyCommand(
          this->escort_.vehicle.model,
          escortCommand,
          this->escort_.vehicle.rotors,
          this->escort_.vehicle.rotorVisualSpeed,
          dt);
      this->ApplyCommand(
          this->pincer_.vehicle.model,
          pincerCommand,
          this->pincer_.vehicle.rotors,
          this->pincer_.vehicle.rotorVisualSpeed,
          dt);
      return;
    }

    const auto attackerGuidance = this->UpdateAttacker(dt);
    const auto attackerCommand = this->TrackGuidance(
        this->attacker_.model,
        this->attacker_.velocityState,
        this->attacker_.yawState,
        attackerGuidance,
        dt);

    const auto strikerGuidance = this->UpdateStriker(attackerCommand);
    const auto strikerCommand = this->TrackGuidance(
        this->striker_.model,
        this->striker_.velocityState,
        this->striker_.yawState,
        strikerGuidance,
        dt);

    const auto escortGuidance = this->UpdateSupportPreImpact(this->escort_, this->pincer_, attackerCommand, 0.35);
    const auto escortCommand = this->TrackGuidance(
        this->escort_.vehicle.model,
        this->escort_.vehicle.velocityState,
        this->escort_.vehicle.yawState,
        escortGuidance,
        dt);

    const auto pincerGuidance = this->UpdateSupportPreImpact(this->pincer_, this->escort_, attackerCommand, -0.35);
    const auto pincerCommand = this->TrackGuidance(
        this->pincer_.vehicle.model,
        this->pincer_.vehicle.velocityState,
        this->pincer_.vehicle.yawState,
        pincerGuidance,
        dt);

    const double separation = (attackerCommand.position - strikerCommand.position).Length();
    const double horizontalSeparation =
        HorizontalDistance(attackerCommand.position, strikerCommand.position);
    const double verticalSeparation =
        std::abs(attackerCommand.position.Z() - strikerCommand.position.Z());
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
        this->impactDistance_ + 0.20 * commitBlend + 0.34 * softImpactBlend;
    const bool closeEnoughForImpact =
        separation <= effectiveImpactDistance && horizontalSeparation <= effectiveImpactDistance &&
        verticalSeparation <= 0.85;

    if (this->strikerStage_ == StrikerStage::kCommit &&
        this->attackerStage_ == AttackerStage::kAttackRun &&
        closeEnoughForImpact)
    {
      this->TriggerImpact(attackerCommand, strikerCommand);
      this->UpdateEntangledPair(dt);

      const auto escortRecoveryGuidance = this->UpdateSupportRecovery(this->escort_);
      const auto escortRecoveryCommand = this->TrackGuidance(
          this->escort_.vehicle.model,
          this->escort_.vehicle.velocityState,
          this->escort_.vehicle.yawState,
          escortRecoveryGuidance,
          dt);

      const auto pincerRecoveryGuidance = this->UpdateSupportRecovery(this->pincer_);
      const auto pincerRecoveryCommand = this->TrackGuidance(
          this->pincer_.vehicle.model,
          this->pincer_.vehicle.velocityState,
          this->pincer_.vehicle.yawState,
          pincerRecoveryGuidance,
          dt);

      this->ApplyCommand(
          this->escort_.vehicle.model,
          escortRecoveryCommand,
          this->escort_.vehicle.rotors,
          this->escort_.vehicle.rotorVisualSpeed,
          dt);
      this->ApplyCommand(
          this->pincer_.vehicle.model,
          pincerRecoveryCommand,
          this->pincer_.vehicle.rotors,
          this->pincer_.vehicle.rotorVisualSpeed,
          dt);
      return;
    }

    this->ApplyCommand(
        this->attacker_.model,
        attackerCommand,
        this->attacker_.rotors,
        this->attacker_.rotorVisualSpeed,
        dt);
    this->ApplyCommand(
        this->striker_.model,
        strikerCommand,
        this->striker_.rotors,
        this->striker_.rotorVisualSpeed,
        dt);
    this->ApplyCommand(
        this->escort_.vehicle.model,
        escortCommand,
        this->escort_.vehicle.rotors,
        this->escort_.vehicle.rotorVisualSpeed,
        dt);
    this->ApplyCommand(
        this->pincer_.vehicle.model,
        pincerCommand,
        this->pincer_.vehicle.rotors,
        this->pincer_.vehicle.rotorVisualSpeed,
        dt);
  }

  VehicleState attacker_;
  VehicleState striker_;
  SupportControl escort_;
  SupportControl pincer_;

  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;
  common::Time lastUpdateTime_;

  std::array<double, 4> rotorDirections_{1.0, 1.0, -1.0, -1.0};

  ignition::math::Vector3d attackerIngressPoint_{-14.0, -4.8, 7.3};
  ignition::math::Vector3d attackTarget_{24.0, 5.2, 6.9};
  ignition::math::Vector3d attackExitPoint_{30.0, 7.0, 6.9};
  ignition::math::Vector3d strikerRoutePoint_{5.2, 1.8, 8.6};
  ignition::math::Vector3d attackPathDirection_{1.0, 0.0, 0.0};
  ignition::math::Vector3d attackPathRight_{0.0, 1.0, 0.0};

  ignition::math::Vector3d entangledCenter_{0.0, 0.0, 0.0};
  ignition::math::Vector3d entangledVelocity_{0.0, 0.0, 0.0};

  double attackerStartupDelay_{0.5};
  double attackerTakeoffHeight_{7.4};
  double attackerTakeoffDuration_{2.5};
  double attackerCruiseSpeed_{6.95};
  double attackerPostTargetMargin_{12.0};
  double attackWaveAmplitude_{7.8};
  double attackWaveCycles_{5.6};
  double attackVerticalAmplitude_{2.1};
  double attackVerticalCycles_{3.3};
  double attackDetectionProgress_{0.05};
  double interceptorLaunchDelayAfterEntry_{1.3};
  double attackRunDistance_{0.0};
  double attackRunLength_{1.0};

  double strikerScrambleDelay_{0.35};
  double strikerTakeoffHeight_{8.5};
  double strikerTakeoffDuration_{1.7};
  double strikerCruiseSpeed_{5.70};
  double strikerTerminalSpeed_{6.35};
  double strikerShadowDuration_{3.7};
  double strikerShadowDistance_{5.7};
  double strikerShadowLateral_{2.1};
  double forceImpactTime_{2.7};

  double safeSeparation_{1.2};
  double impactDistance_{0.78};
  double entangledChaseDuration_{3.3};
  double entangledSinkRate_{3.2};
  double entangledDrag_{0.22};
  double entangledGroundZ_{0.18};

  double scenarioTime_{0.0};
  double attackerEntryTime_{0.0};
  double detectionTime_{0.0};
  double strikerRouteStartTime_{0.0};
  double shadowStartTime_{0.0};
  double commitStartTime_{0.0};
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
};

GZ_REGISTER_MODEL_PLUGIN(TripleInterceptorPlugin)
}  // namespace gazebo
