#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <utility>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class DroneInterceptPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->interceptorModel_ = std::move(model);
    this->world_ = this->interceptorModel_->GetWorld();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->attackerModelName_ =
        sdf->HasElement("attacker_model") ? sdf->Get<std::string>("attacker_model") : "attacker_drone";

    this->attackerStartupDelay_ =
        sdf->HasElement("attacker_startup_delay") ? sdf->Get<double>("attacker_startup_delay") : 0.8;
    this->attackerTakeoffHeight_ =
        sdf->HasElement("attacker_takeoff_height") ? sdf->Get<double>("attacker_takeoff_height") : 6.8;
    this->attackerTakeoffDuration_ =
        sdf->HasElement("attacker_takeoff_duration") ? sdf->Get<double>("attacker_takeoff_duration") : 3.2;
    this->attackerCruiseSpeed_ =
        sdf->HasElement("attacker_cruise_speed") ? sdf->Get<double>("attacker_cruise_speed") : 3.8;
    this->attackerPostTargetMargin_ =
        sdf->HasElement("attacker_post_target_margin") ? sdf->Get<double>("attacker_post_target_margin") : 10.0;

    this->attackerIngressPoint_.X() =
        sdf->HasElement("attacker_ingress_x") ? sdf->Get<double>("attacker_ingress_x") : -12.0;
    this->attackerIngressPoint_.Y() =
        sdf->HasElement("attacker_ingress_y") ? sdf->Get<double>("attacker_ingress_y") : -4.0;
    this->attackerIngressPoint_.Z() =
        sdf->HasElement("attacker_ingress_z") ? sdf->Get<double>("attacker_ingress_z") : 6.8;

    this->attackTarget_.X() =
        sdf->HasElement("attack_target_x") ? sdf->Get<double>("attack_target_x") : 23.0;
    this->attackTarget_.Y() =
        sdf->HasElement("attack_target_y") ? sdf->Get<double>("attack_target_y") : 4.0;
    this->attackTarget_.Z() =
        sdf->HasElement("attack_target_z") ? sdf->Get<double>("attack_target_z") : 6.6;

    this->attackWaveAmplitude_ =
        sdf->HasElement("attack_wave_amplitude") ? sdf->Get<double>("attack_wave_amplitude") : 5.2;
    this->attackWaveCycles_ =
        sdf->HasElement("attack_wave_cycles") ? sdf->Get<double>("attack_wave_cycles") : 3.4;
    this->attackVerticalAmplitude_ = sdf->HasElement("attack_vertical_amplitude")
                                         ? sdf->Get<double>("attack_vertical_amplitude")
                                         : 1.2;
    this->attackVerticalCycles_ =
        sdf->HasElement("attack_vertical_cycles") ? sdf->Get<double>("attack_vertical_cycles") : 1.9;
    this->attackDetectionProgress_ = sdf->HasElement("attack_detection_progress")
                                         ? sdf->Get<double>("attack_detection_progress")
                                         : 0.16;

    this->interceptorScrambleDelay_ = sdf->HasElement("interceptor_scramble_delay")
                                          ? sdf->Get<double>("interceptor_scramble_delay")
                                          : (sdf->HasElement("interceptor_launch_delay")
                                                 ? sdf->Get<double>("interceptor_launch_delay")
                                                 : 0.45);
    this->interceptorTakeoffHeight_ =
        sdf->HasElement("interceptor_takeoff_height") ? sdf->Get<double>("interceptor_takeoff_height") : 8.2;
    this->interceptorTakeoffDuration_ =
        sdf->HasElement("interceptor_takeoff_duration") ? sdf->Get<double>("interceptor_takeoff_duration") : 1.8;
    this->interceptorHoverDuration_ =
        sdf->HasElement("interceptor_hover_duration") ? sdf->Get<double>("interceptor_hover_duration") : 1.2;
    this->interceptorCruiseSpeed_ =
        sdf->HasElement("interceptor_cruise_speed") ? sdf->Get<double>("interceptor_cruise_speed") : 6.6;
    this->interceptorTerminalSpeed_ = sdf->HasElement("interceptor_terminal_speed")
                                          ? sdf->Get<double>("interceptor_terminal_speed")
                                          : 7.8;

    this->interceptorRoutePoint_.X() =
        sdf->HasElement("interceptor_route_x") ? sdf->Get<double>("interceptor_route_x") : 1.0;
    this->interceptorRoutePoint_.Y() =
        sdf->HasElement("interceptor_route_y") ? sdf->Get<double>("interceptor_route_y") : 11.0;
    this->interceptorRoutePoint_.Z() =
        sdf->HasElement("interceptor_route_z") ? sdf->Get<double>("interceptor_route_z") : 8.2;

    this->interceptorPursuitDuration_ = sdf->HasElement("interceptor_pursuit_duration")
                                            ? sdf->Get<double>("interceptor_pursuit_duration")
                                            : 5.2;
    this->interceptorShadowDistance_ = sdf->HasElement("interceptor_shadow_distance")
                                           ? sdf->Get<double>("interceptor_shadow_distance")
                                           : 4.0;
    this->interceptorCrossAmplitude_ = sdf->HasElement("interceptor_cross_amplitude")
                                           ? sdf->Get<double>("interceptor_cross_amplitude")
                                           : 2.5;
    this->interceptorCrossPeriod_ =
        sdf->HasElement("interceptor_cross_period") ? sdf->Get<double>("interceptor_cross_period") : 1.9;
    this->safeSeparation_ =
        sdf->HasElement("safe_separation") ? sdf->Get<double>("safe_separation") : 1.15;

    this->impactDistance_ =
        sdf->HasElement("impact_distance") ? sdf->Get<double>("impact_distance") : 0.52;
    this->crashGravity_ =
        sdf->HasElement("crash_gravity") ? sdf->Get<double>("crash_gravity") : 8.6;
    this->crashDrag_ = sdf->HasElement("crash_drag") ? sdf->Get<double>("crash_drag") : 0.18;
    this->crashGroundZ_ =
        sdf->HasElement("crash_ground_z") ? sdf->Get<double>("crash_ground_z") : 0.18;

    this->attackerStartupDelay_ = std::max(this->attackerStartupDelay_, 0.0);
    this->attackerTakeoffHeight_ = std::max(this->attackerTakeoffHeight_, 1.0);
    this->attackerTakeoffDuration_ = std::max(this->attackerTakeoffDuration_, 0.5);
    this->attackerCruiseSpeed_ = std::max(this->attackerCruiseSpeed_, 0.8);
    this->attackerPostTargetMargin_ = std::max(this->attackerPostTargetMargin_, 1.0);
    this->attackWaveAmplitude_ = std::max(this->attackWaveAmplitude_, 0.0);
    this->attackWaveCycles_ = std::max(this->attackWaveCycles_, 0.0);
    this->attackVerticalAmplitude_ = std::max(this->attackVerticalAmplitude_, 0.0);
    this->attackVerticalCycles_ = std::max(this->attackVerticalCycles_, 0.0);
    this->attackDetectionProgress_ = Clamp(this->attackDetectionProgress_, 0.01, 0.95);

    this->interceptorScrambleDelay_ = std::max(this->interceptorScrambleDelay_, 0.0);
    this->interceptorTakeoffHeight_ = std::max(this->interceptorTakeoffHeight_, 1.0);
    this->interceptorTakeoffDuration_ = std::max(this->interceptorTakeoffDuration_, 0.5);
    this->interceptorHoverDuration_ = std::max(this->interceptorHoverDuration_, 0.2);
    this->interceptorCruiseSpeed_ = std::max(this->interceptorCruiseSpeed_, 1.0);
    this->interceptorTerminalSpeed_ = std::max(this->interceptorTerminalSpeed_, 1.0);
    this->interceptorPursuitDuration_ = std::max(this->interceptorPursuitDuration_, 1.0);
    this->interceptorShadowDistance_ = std::max(this->interceptorShadowDistance_, 0.5);
    this->interceptorCrossAmplitude_ = std::max(this->interceptorCrossAmplitude_, 0.0);
    this->interceptorCrossPeriod_ = std::max(this->interceptorCrossPeriod_, 0.4);
    this->safeSeparation_ = std::max(this->safeSeparation_, 0.2);

    this->impactDistance_ = std::max(this->impactDistance_, 0.15);
    this->crashGravity_ = std::max(this->crashGravity_, 1.0);
    this->crashDrag_ = std::max(this->crashDrag_, 0.0);
    this->crashGroundZ_ = std::max(this->crashGroundZ_, 0.0);

    const auto interceptorPose = this->interceptorModel_->WorldPose();
    this->interceptorOrigin_ = interceptorPose.Pos();
    this->interceptorHomeYaw_ = interceptorPose.Rot().Yaw();
    this->interceptorYawState_ = this->interceptorHomeYaw_;
    this->interceptorVelocityState_ = ignition::math::Vector3d::Zero;

    this->ConfigureModel(this->interceptorModel_, this->interceptorRotors_);
    this->ResolveAttacker();

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&DroneInterceptPlugin::OnUpdate, this, std::placeholders::_1));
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

  enum class AttackerStage
  {
    kHold,
    kTakeoff,
    kIngress,
    kAttackRun,
  };

  enum class InterceptorStage
  {
    kStandby,
    kTakeoff,
    kRoute,
    kPursuit,
    kCommit,
  };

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
    while (angle > M_PI)
    {
      angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI)
    {
      angle += 2.0 * M_PI;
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
      default:
        return "attack_run";
    }
  }

  static const char *InterceptorStageName(InterceptorStage stage)
  {
    switch (stage)
    {
      case InterceptorStage::kStandby:
        return "standby";
      case InterceptorStage::kTakeoff:
        return "takeoff";
      case InterceptorStage::kRoute:
        return "hover";
      case InterceptorStage::kPursuit:
        return "search_track";
      case InterceptorStage::kCommit:
      default:
        return "commit";
    }
  }

  void TransitionAttackerStage(AttackerStage stage)
  {
    if (this->attackerStage_ == stage)
    {
      return;
    }
    this->attackerStage_ = stage;
    std::cout << "[drone_intercept_demo] attacker -> " << AttackerStageName(stage) << std::endl;
  }

  void TransitionInterceptorStage(InterceptorStage stage)
  {
    if (this->interceptorStage_ == stage)
    {
      return;
    }
    this->interceptorStage_ = stage;
    if (stage == InterceptorStage::kRoute)
    {
      this->hoverStartTime_ = this->scenarioTime_;
    }
    if (stage == InterceptorStage::kPursuit)
    {
      this->pursuitStartTime_ = this->scenarioTime_;
    }
    if (stage == InterceptorStage::kCommit)
    {
      this->commitStartTime_ = this->scenarioTime_;
    }
    std::cout << "[drone_intercept_demo] interceptor -> " << InterceptorStageName(stage) << std::endl;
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
    std::cout << "[drone_intercept_demo] defense radar locked attacker" << std::endl;
  }

  bool ResolveAttacker()
  {
    if (!this->attackerModel_)
    {
      this->attackerModel_ = this->world_->ModelByName(this->attackerModelName_);
    }
    if (!this->attackerModel_)
    {
      return false;
    }

    if (!this->attackerReady_)
    {
      this->ConfigureModel(this->attackerModel_, this->attackerRotors_);
      const auto attackerPose = this->attackerModel_->WorldPose();
      this->attackerOrigin_ = attackerPose.Pos();
      this->attackerHomeYaw_ = attackerPose.Rot().Yaw();
      this->attackerYawState_ = this->attackerHomeYaw_;
      this->attackerVelocityState_ = ignition::math::Vector3d::Zero;

      ignition::math::Vector3d attackDirection = this->attackTarget_ - this->attackerIngressPoint_;
      attackDirection.Z() = 0.0;
      if (attackDirection.Length() < 1e-6)
      {
        attackDirection = HorizontalDirectionFromYaw(this->attackerHomeYaw_);
      }
      attackDirection.Normalize();

      this->attackPathDirection_ = attackDirection;
      this->attackPathRight_ = RightDirection(attackDirection);
      this->attackExitPoint_ =
          this->attackTarget_ + attackDirection * this->attackerPostTargetMargin_;
      this->attackExitPoint_.Z() = this->attackTarget_.Z();
      this->attackRunLength_ = std::max(
          HorizontalDistance(this->attackerIngressPoint_, this->attackExitPoint_), 1.0);

      this->attackerReady_ = true;
      std::cout << "[drone_intercept_demo] attacker locked: " << this->attackerModelName_ << std::endl;
      std::cout << "[drone_intercept_demo] attacker -> " << AttackerStageName(this->attackerStage_) << std::endl;
      std::cout << "[drone_intercept_demo] interceptor -> " << InterceptorStageName(this->interceptorStage_)
                << std::endl;
    }

    return true;
  }

  ignition::math::Vector3d StepTowards(const ignition::math::Vector3d &current,
                                       const ignition::math::Vector3d &target,
                                       double horizontalSpeed,
                                       double verticalSpeed,
                                       double dt) const
  {
    ignition::math::Vector3d next = current;
    const ignition::math::Vector3d delta = target - current;
    const double xyDistance = std::hypot(delta.X(), delta.Y());
    const double maxHorizontalStep = std::max(horizontalSpeed, 0.0) * dt;

    if (xyDistance > 1e-6)
    {
      const double horizontalScale = xyDistance <= maxHorizontalStep ? 1.0 : maxHorizontalStep / xyDistance;
      next.X() += delta.X() * horizontalScale;
      next.Y() += delta.Y() * horizontalScale;
    }

    const double maxVerticalStep = std::max(verticalSpeed, 0.0) * dt;
    next.Z() += Clamp(delta.Z(), -maxVerticalStep, maxVerticalStep);
    return next;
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
        p0 + this->attackPathDirection_ * (0.20 * this->attackRunLength_) +
        this->attackPathRight_ * (1.10 * this->attackWaveAmplitude_ + 1.2) +
        ignition::math::Vector3d(0.0, 0.0, 0.95 * this->attackVerticalAmplitude_ + 0.35);
    const ignition::math::Vector3d p2 =
        p0 + this->attackPathDirection_ * (0.46 * this->attackRunLength_) -
        this->attackPathRight_ * (1.35 * this->attackWaveAmplitude_ + 1.0) +
        ignition::math::Vector3d(0.0, 0.0, -0.85 * this->attackVerticalAmplitude_ - 0.25);
    const ignition::math::Vector3d p3 =
        p0 + this->attackPathDirection_ * (0.72 * this->attackRunLength_) +
        this->attackPathRight_ * (0.85 * this->attackWaveAmplitude_ + 0.8) +
        ignition::math::Vector3d(0.0, 0.0, 0.55 * this->attackVerticalAmplitude_ + 0.15);
    const ignition::math::Vector3d p4 = this->attackExitPoint_;

    ignition::math::Vector3d point;
    if (phase < 0.22)
    {
      point = interpolate(p0, p1, SmoothBlend(phase / 0.22));
    }
    else if (phase < 0.52)
    {
      point = interpolate(p1, p2, SmoothBlend((phase - 0.22) / 0.30));
    }
    else if (phase < 0.80)
    {
      point = interpolate(p2, p3, SmoothBlend((phase - 0.52) / 0.28));
    }
    else
    {
      point = interpolate(p3, p4, SmoothBlend((phase - 0.80) / 0.20));
    }

    const double envelope = std::sin(M_PI * phase);
    const double secondaryLateral =
        0.28 * this->attackWaveAmplitude_ * envelope *
        std::sin(2.0 * M_PI * (this->attackWaveCycles_ + 1.4) * phase + 0.35);
    const double secondaryVertical =
        0.18 * this->attackVerticalAmplitude_ * envelope *
        std::cos(2.0 * M_PI * (this->attackVerticalCycles_ + 1.8) * phase - 0.25);
    point += this->attackPathRight_ * secondaryLateral;
    point.Z() += secondaryVertical;
    return point;
  }

  void AnimateRotors(std::array<physics::JointPtr, 4> &rotors, double &visualSpeed, double dt, double thrustRatio)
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
    desiredVelocity.X() += 1.05 * error.X();
    desiredVelocity.Y() += 1.05 * error.Y();
    desiredVelocity.Z() += 1.35 * error.Z();

    ignition::math::Vector3d desiredHorizontal(desiredVelocity.X(), desiredVelocity.Y(), 0.0);
    const double horizontalNorm = desiredHorizontal.Length();
    if (horizontalNorm > target.horizontalSpeedLimit && horizontalNorm > 1e-6)
    {
      desiredHorizontal *= target.horizontalSpeedLimit / horizontalNorm;
      desiredVelocity.X() = desiredHorizontal.X();
      desiredVelocity.Y() = desiredHorizontal.Y();
    }
    desiredVelocity.Z() = Clamp(desiredVelocity.Z(), -target.verticalSpeedLimit, target.verticalSpeedLimit);

    velocityState.X() = MoveTowards(
        velocityState.X(), desiredVelocity.X(), target.horizontalAcceleration * dt);
    velocityState.Y() = MoveTowards(
        velocityState.Y(), desiredVelocity.Y(), target.horizontalAcceleration * dt);
    velocityState.Z() = MoveTowards(
        velocityState.Z(), desiredVelocity.Z(), target.verticalAcceleration * dt);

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
        0.90);
    return command;
  }

  GuidanceTarget UpdateAttacker(double dt)
  {
    const auto currentPose = this->attackerModel_->WorldPose();
    GuidanceTarget target;
    target.preferredYaw = this->attackerYawState_;
    target.horizontalSpeedLimit = this->attackerCruiseSpeed_;
    target.verticalSpeedLimit = 2.0;
    target.horizontalAcceleration = 3.0;
    target.verticalAcceleration = 3.0;
    target.maxYawRate = 1.25;
    target.rotorBase = 0.46;

    if (this->attackerStage_ == AttackerStage::kHold)
    {
      if (this->scenarioTime_ >= this->attackerStartupDelay_)
      {
        this->TransitionAttackerStage(AttackerStage::kTakeoff);
      }
      target.position = this->attackerOrigin_;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = this->attackerHomeYaw_;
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
          this->attackerOrigin_ + ignition::math::Vector3d(0.0, 0.0, this->attackerTakeoffHeight_);
      const double verticalSpeed = this->attackerTakeoffHeight_ / this->attackerTakeoffDuration_;
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.08, 0.10))
      {
        this->TransitionAttackerStage(AttackerStage::kIngress);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = ignition::math::Vector3d(0.0, 0.0, verticalSpeed);
      target.preferredYaw = this->attackerHomeYaw_;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = verticalSpeed * 1.10;
      target.horizontalAcceleration = 2.4;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 0.9;
      target.rotorBase = 0.66;
      return target;
    }

    if (this->attackerStage_ == AttackerStage::kIngress)
    {
      const auto ingressDirection = this->NormalizeHorizontal(
          this->attackerIngressPoint_ - currentPose.Pos(), HorizontalDirectionFromYaw(this->attackerHomeYaw_));
      if (this->ReachedWaypoint(currentPose.Pos(), this->attackerIngressPoint_, 0.35, 0.20))
      {
        this->attackRunDistance_ = 0.0;
        this->TransitionAttackerStage(AttackerStage::kAttackRun);
      }
      target.position = this->attackerIngressPoint_;
      target.feedforwardVelocity = ingressDirection * (this->attackerCruiseSpeed_ * 0.90);
      target.preferredYaw = this->HeadingForVector(ingressDirection, this->attackerHomeYaw_);
      target.horizontalSpeedLimit = this->attackerCruiseSpeed_ * 1.03;
      target.verticalSpeedLimit = 1.5;
      target.horizontalAcceleration = 2.8;
      target.verticalAcceleration = 2.4;
      target.maxYawRate = 1.0;
      target.rotorBase = 0.50;
      return target;
    }

    this->attackRunDistance_ += this->attackerCruiseSpeed_ * dt;
    const auto targetPoint = this->AttackRunPoint(this->attackRunDistance_);
    const auto lookaheadPoint = this->AttackRunPoint(this->attackRunDistance_ + 3.2);
    const double attackProgress = Clamp(this->attackRunDistance_ / this->attackRunLength_, 0.0, 1.0);
    if (!this->targetDetected_ && attackProgress >= this->attackDetectionProgress_)
    {
      this->TriggerDetection();
    }

    auto runDirection =
        this->NormalizeHorizontal(lookaheadPoint - targetPoint, HorizontalDirectionFromYaw(this->attackerYawState_));
    target.position = targetPoint;
    target.feedforwardVelocity = runDirection * this->attackerCruiseSpeed_;
    target.feedforwardVelocity.Z() =
        Clamp((lookaheadPoint.Z() - targetPoint.Z()) * 0.95, -0.9, 0.9);
    target.preferredYaw = this->HeadingForVector(runDirection, currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->attackerCruiseSpeed_ * 1.10;
    target.verticalSpeedLimit = 1.5;
    target.horizontalAcceleration = 2.7;
    target.verticalAcceleration = 2.3;
    target.maxYawRate = 1.15;
    target.rotorBase = 0.44;
    return target;
  }

  GuidanceTarget UpdateInterceptor(const Command &attackerCommand, double dt)
  {
    const auto currentPose = this->interceptorModel_->WorldPose();
    const auto attackerPose = this->attackerModel_->WorldPose();
    const double attackerYaw = this->HeadingForVector(attackerCommand.velocity, attackerCommand.yaw);
    const auto attackerForward = HorizontalDirectionFromYaw(attackerYaw);
    const auto attackerRight = RightDirection(attackerForward);
    GuidanceTarget target;
    target.preferredYaw = this->interceptorYawState_;
    target.horizontalSpeedLimit = this->interceptorCruiseSpeed_;
    target.verticalSpeedLimit = 2.4;
    target.horizontalAcceleration = 4.4;
    target.verticalAcceleration = 4.4;
    target.maxYawRate = 1.9;
    target.rotorBase = 0.62;

    if (this->interceptorStage_ == InterceptorStage::kStandby)
    {
      if (this->targetDetected_ &&
          this->scenarioTime_ >= this->detectionTime_ + this->interceptorScrambleDelay_)
      {
        this->TransitionInterceptorStage(InterceptorStage::kTakeoff);
      }
      target.position = this->interceptorOrigin_;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw = this->interceptorHomeYaw_;
      target.horizontalSpeedLimit = 0.5;
      target.verticalSpeedLimit = 0.8;
      target.horizontalAcceleration = 2.4;
      target.verticalAcceleration = 2.8;
      target.maxYawRate = 0.9;
      target.rotorBase = 0.18;
      return target;
    }

    if (this->interceptorStage_ == InterceptorStage::kTakeoff)
    {
      const ignition::math::Vector3d targetPosition =
          this->interceptorOrigin_ + ignition::math::Vector3d(0.0, 0.0, this->interceptorTakeoffHeight_);
      const double verticalSpeed = this->interceptorTakeoffHeight_ / this->interceptorTakeoffDuration_;
      if (this->ReachedWaypoint(currentPose.Pos(), targetPosition, 0.08, 0.12))
      {
        this->TransitionInterceptorStage(InterceptorStage::kRoute);
      }
      target.position = targetPosition;
      target.feedforwardVelocity = ignition::math::Vector3d(0.0, 0.0, verticalSpeed);
      target.preferredYaw = this->interceptorHomeYaw_;
      target.horizontalSpeedLimit = 0.6;
      target.verticalSpeedLimit = verticalSpeed * 1.10;
      target.horizontalAcceleration = 3.6;
      target.verticalAcceleration = 4.4;
      target.maxYawRate = 1.2;
      target.rotorBase = 0.74;
      return target;
    }

    if (this->interceptorStage_ == InterceptorStage::kRoute)
    {
      const ignition::math::Vector3d hoverPoint =
          this->interceptorOrigin_ + ignition::math::Vector3d(0.0, 0.0, this->interceptorTakeoffHeight_);
      const double hoverElapsed = this->scenarioTime_ - this->hoverStartTime_;
      if (hoverElapsed >= this->interceptorHoverDuration_)
      {
        this->TransitionInterceptorStage(InterceptorStage::kPursuit);
      }
      const double scanBias =
          0.22 * std::sin(2.0 * M_PI * hoverElapsed / std::max(this->interceptorHoverDuration_, 0.6));
      target.position = hoverPoint;
      target.feedforwardVelocity = ignition::math::Vector3d::Zero;
      target.preferredYaw =
          WrapAngle(this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw()) + scanBias);
      target.horizontalSpeedLimit = 0.45;
      target.verticalSpeedLimit = 0.8;
      target.horizontalAcceleration = 2.8;
      target.verticalAcceleration = 3.0;
      target.maxYawRate = 1.4;
      target.rotorBase = 0.58;
      return target;
    }

    if (this->interceptorStage_ == InterceptorStage::kPursuit)
    {
      const double pursuitElapsed = this->scenarioTime_ - this->pursuitStartTime_;
      const double blend = Clamp(pursuitElapsed / this->interceptorPursuitDuration_, 0.0, 1.0);
      const double crossPhase = 2.0 * M_PI * pursuitElapsed / this->interceptorCrossPeriod_;
      const double trailingOffset = this->interceptorShadowDistance_ * (0.18 + 0.22 * blend);
      const double forwardLead = 2.2 * (1.0 - 0.55 * blend);
      const double lateralAmplitude = this->interceptorCrossAmplitude_ * (0.80 - 0.30 * blend);
      const double lateralBias = lateralAmplitude * std::sin(crossPhase);
      const double verticalBias = 0.50 + 0.32 * std::sin(0.6 * crossPhase + 0.7);

      ignition::math::Vector3d aimPoint =
          attackerPose.Pos() + attackerForward * forwardLead - attackerForward * trailingOffset +
          attackerRight * lateralBias +
          ignition::math::Vector3d(0.0, 0.0, verticalBias);

      const double separation = (attackerPose.Pos() - currentPose.Pos()).Length();
      if (separation < this->safeSeparation_ + 0.6)
      {
        aimPoint -= attackerForward * (this->safeSeparation_ + 0.7 - separation);
        const double biasSign = lateralBias >= 0.0 ? 1.0 : -1.0;
        aimPoint += attackerRight * 0.8 * biasSign;
      }

      if (pursuitElapsed >= this->interceptorPursuitDuration_)
      {
        this->TransitionInterceptorStage(InterceptorStage::kCommit);
      }

      ignition::math::Vector3d lookaheadPoint =
          attackerPose.Pos() + attackerCommand.velocity * 0.8 +
          attackerForward * (forwardLead * 0.55) -
          attackerForward * (trailingOffset * 0.20) +
          attackerRight * (this->interceptorCrossAmplitude_ * std::sin(crossPhase + 0.55)) +
          ignition::math::Vector3d(0.0, 0.0, 0.30);
      auto pursuitDirection = this->NormalizeHorizontal(
          lookaheadPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->interceptorYawState_));

      target.position = aimPoint;
      target.feedforwardVelocity = attackerCommand.velocity * 0.50 + pursuitDirection * this->interceptorCruiseSpeed_;
      target.preferredYaw = this->HeadingForVector(attackerPose.Pos() - currentPose.Pos(), currentPose.Rot().Yaw());
      target.horizontalSpeedLimit = this->interceptorCruiseSpeed_ * 1.02;
      target.verticalSpeedLimit = 2.4;
      target.horizontalAcceleration = 3.8;
      target.verticalAcceleration = 3.2;
      target.maxYawRate = 1.9;
      target.rotorBase = 0.64;
      return target;
    }

    const double separation = (attackerPose.Pos() - currentPose.Pos()).Length();
    const double commitElapsed = this->scenarioTime_ - this->commitStartTime_;
    const double leadTime = Clamp(separation / this->interceptorTerminalSpeed_, 0.05, 0.35);
    ignition::math::Vector3d aimPoint = attackerPose.Pos() + attackerCommand.velocity * leadTime;
    aimPoint += attackerRight * 0.06 * std::sin(2.2 * commitElapsed);
    aimPoint.Z() = attackerPose.Pos().Z();
    auto commitDirection = this->NormalizeHorizontal(
        aimPoint - currentPose.Pos(), HorizontalDirectionFromYaw(this->interceptorYawState_));
    target.position = aimPoint;
    target.feedforwardVelocity = attackerCommand.velocity * 0.55 + commitDirection * this->interceptorTerminalSpeed_;
    target.preferredYaw = this->HeadingForVector(aimPoint - currentPose.Pos(), currentPose.Rot().Yaw());
    target.horizontalSpeedLimit = this->interceptorTerminalSpeed_;
    target.verticalSpeedLimit = 2.8;
    target.horizontalAcceleration = 5.4;
    target.verticalAcceleration = 4.6;
    target.maxYawRate = 2.3;
    target.rotorBase = 0.72;
    return target;
  }

  void TriggerImpact(const Command &attackerCommand, const Command &interceptorCommand)
  {
    this->impactTriggered_ = true;
    this->crashElapsed_ = 0.0;
    this->crashCenter_ = 0.5 * (attackerCommand.position + interceptorCommand.position);
    this->crashVelocity_ = 0.5 * (attackerCommand.velocity + interceptorCommand.velocity);

    if (this->crashVelocity_.Length() < 0.5)
    {
      this->crashVelocity_ = attackerCommand.velocity;
    }
    if (this->crashVelocity_.Length() < 0.5)
    {
      this->crashVelocity_ = ignition::math::Vector3d(3.0, 0.0, 0.0);
    }

    this->crashVelocity_.Z() = std::min(attackerCommand.velocity.Z(), interceptorCommand.velocity.Z()) - 0.8;
    this->crashYaw_ = this->HeadingForVector(this->crashVelocity_, attackerCommand.yaw);

    std::cout << "[drone_intercept_demo] impact at t=" << this->scenarioTime_ << "s"
              << " near (" << this->crashCenter_.X() << ", " << this->crashCenter_.Y() << ", "
              << this->crashCenter_.Z() << ")" << std::endl;
  }

  void UpdateCrash(double dt)
  {
    this->crashElapsed_ += dt;

    if (!this->crashGrounded_)
    {
      this->crashVelocity_.Z() -= this->crashGravity_ * dt;
      const double dragScale = std::exp(-this->crashDrag_ * dt);
      this->crashVelocity_.X() *= dragScale;
      this->crashVelocity_.Y() *= dragScale;
      this->crashCenter_ += this->crashVelocity_ * dt;

      if (this->crashCenter_.Z() <= this->crashGroundZ_)
      {
        this->crashCenter_.Z() = this->crashGroundZ_;
        this->crashVelocity_ = ignition::math::Vector3d(0.0, 0.0, 0.0);
        this->crashGrounded_ = true;
        std::cout << "[drone_intercept_demo] both drones down" << std::endl;
      }
    }

    const double tumbleYaw =
        WrapAngle(this->crashYaw_ + 0.55 * this->crashElapsed_ + 0.35 * std::sin(0.9 * this->crashElapsed_));
    const double tumbleRoll =
        this->crashGrounded_ ? 1.18 : 0.32 + 0.55 * std::sin(2.8 * this->crashElapsed_);
    const double tumblePitch =
        this->crashGrounded_ ? -0.42 : -0.22 + 0.48 * std::cos(2.1 * this->crashElapsed_);

    const auto forward = HorizontalDirectionFromYaw(tumbleYaw);
    const auto right = RightDirection(forward);
    const double separation = this->crashGrounded_ ? 0.22 : 0.16;
    const double attackerLift = this->crashGrounded_ ? 0.16 : 0.08;
    const double interceptorLift = this->crashGrounded_ ? 0.11 : 0.02;

    const ignition::math::Vector3d attackerPosition =
        this->crashCenter_ + right * separation + ignition::math::Vector3d(0.0, 0.0, attackerLift);
    const ignition::math::Vector3d interceptorPosition =
        this->crashCenter_ - right * separation + ignition::math::Vector3d(0.0, 0.0, interceptorLift);

    const ignition::math::Vector3d angularVelocity =
        this->crashGrounded_ ? ignition::math::Vector3d(0.0, 0.0, 0.0)
                             : ignition::math::Vector3d(0.9, 1.2, 0.7);

    this->attackerModel_->SetLinearVel(this->crashVelocity_);
    this->attackerModel_->SetAngularVel(angularVelocity);
    this->attackerModel_->SetWorldPose(ignition::math::Pose3d(
        attackerPosition, ignition::math::Quaterniond(tumbleRoll, tumblePitch, tumbleYaw + 0.28)));

    this->interceptorModel_->SetLinearVel(this->crashVelocity_);
    this->interceptorModel_->SetAngularVel(angularVelocity);
    this->interceptorModel_->SetWorldPose(ignition::math::Pose3d(
        interceptorPosition,
        ignition::math::Quaterniond(tumbleRoll + 0.16, tumblePitch - 0.08, tumbleYaw - 0.34)));

    const double crashRotorThrust = this->crashGrounded_ ? 0.0 : Clamp(0.38 - 0.18 * this->crashElapsed_, 0.0, 0.38);
    this->AnimateRotors(this->attackerRotors_, this->attackerRotorVisualSpeed_, dt, crashRotorThrust);
    this->AnimateRotors(this->interceptorRotors_, this->interceptorRotorVisualSpeed_, dt, crashRotorThrust);
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double dt = (info.simTime - this->lastUpdateTime_).Double();
    if (dt <= 0.0)
    {
      return;
    }
    this->lastUpdateTime_ = info.simTime;

    if (!this->ResolveAttacker())
    {
      return;
    }

    this->scenarioTime_ += dt;

    if (this->impactTriggered_)
    {
      this->UpdateCrash(dt);
      return;
    }

    const auto attackerGuidance = this->UpdateAttacker(dt);
    const auto attackerCommand = this->TrackGuidance(
        this->attackerModel_, this->attackerVelocityState_, this->attackerYawState_, attackerGuidance, dt);
    const auto interceptorGuidance = this->UpdateInterceptor(attackerCommand, dt);
    const auto interceptorCommand = this->TrackGuidance(
        this->interceptorModel_,
        this->interceptorVelocityState_,
        this->interceptorYawState_,
        interceptorGuidance,
        dt);

    const double separation = (attackerCommand.position - interceptorCommand.position).Length();
    const double commitElapsed = this->scenarioTime_ - this->commitStartTime_;
    const bool forceImpact =
        this->interceptorStage_ == InterceptorStage::kCommit && commitElapsed >= 2.8;
    if (this->interceptorStage_ == InterceptorStage::kCommit &&
        this->attackerStage_ == AttackerStage::kAttackRun &&
        (separation <= this->impactDistance_ || forceImpact))
    {
      Command attackerImpactCommand = attackerCommand;
      Command interceptorImpactCommand = interceptorCommand;
      if (forceImpact && separation > this->impactDistance_)
      {
        const double attackerYaw = this->HeadingForVector(attackerCommand.velocity, attackerCommand.yaw);
        const auto attackerForward = HorizontalDirectionFromYaw(attackerYaw);
        interceptorImpactCommand.position = attackerCommand.position - attackerForward * 0.25;
        interceptorImpactCommand.velocity = attackerCommand.velocity + attackerForward * 2.5;
        interceptorImpactCommand.yaw = attackerYaw;
      }
      this->TriggerImpact(attackerImpactCommand, interceptorImpactCommand);
      this->UpdateCrash(dt);
      return;
    }

    this->ApplyCommand(this->attackerModel_, attackerCommand, this->attackerRotors_, this->attackerRotorVisualSpeed_, dt);
    this->ApplyCommand(
        this->interceptorModel_, interceptorCommand, this->interceptorRotors_, this->interceptorRotorVisualSpeed_, dt);
  }

  physics::ModelPtr interceptorModel_;
  physics::ModelPtr attackerModel_;
  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;
  common::Time lastUpdateTime_;

  std::array<physics::JointPtr, 4> attackerRotors_;
  std::array<physics::JointPtr, 4> interceptorRotors_;
  std::array<double, 4> rotorDirections_{1.0, 1.0, -1.0, -1.0};

  std::string attackerModelName_;

  ignition::math::Vector3d attackerOrigin_{0.0, 0.0, 0.0};
  ignition::math::Vector3d interceptorOrigin_{0.0, 0.0, 0.0};
  ignition::math::Vector3d attackerIngressPoint_{-12.0, -4.0, 6.8};
  ignition::math::Vector3d attackTarget_{23.0, 4.0, 6.6};
  ignition::math::Vector3d attackExitPoint_{30.0, 6.0, 6.6};
  ignition::math::Vector3d interceptorRoutePoint_{1.0, 11.0, 8.2};
  ignition::math::Vector3d attackPathDirection_{1.0, 0.0, 0.0};
  ignition::math::Vector3d attackPathRight_{0.0, 1.0, 0.0};

  ignition::math::Vector3d crashCenter_{0.0, 0.0, 0.0};
  ignition::math::Vector3d crashVelocity_{0.0, 0.0, 0.0};

  double attackerStartupDelay_{0.8};
  double attackerTakeoffHeight_{6.8};
  double attackerTakeoffDuration_{3.2};
  double attackerCruiseSpeed_{3.8};
  double attackerPostTargetMargin_{10.0};
  double attackWaveAmplitude_{5.2};
  double attackWaveCycles_{3.4};
  double attackVerticalAmplitude_{1.2};
  double attackVerticalCycles_{1.9};
  double attackDetectionProgress_{0.16};
  double attackRunDistance_{0.0};
  double attackRunLength_{1.0};

  double interceptorScrambleDelay_{0.45};
  double interceptorTakeoffHeight_{8.2};
  double interceptorTakeoffDuration_{1.8};
  double interceptorHoverDuration_{1.2};
  double interceptorCruiseSpeed_{6.6};
  double interceptorTerminalSpeed_{7.8};
  double interceptorPursuitDuration_{5.2};
  double interceptorShadowDistance_{4.0};
  double interceptorCrossAmplitude_{2.5};
  double interceptorCrossPeriod_{1.9};
  double safeSeparation_{1.15};

  double impactDistance_{0.52};
  double crashGravity_{8.6};
  double crashDrag_{0.18};
  double crashGroundZ_{0.18};

  double attackerHomeYaw_{0.0};
  double interceptorHomeYaw_{0.0};
  double attackerYawState_{0.0};
  double interceptorYawState_{0.0};
  double attackerRotorVisualSpeed_{0.0};
  double interceptorRotorVisualSpeed_{0.0};
  double scenarioTime_{0.0};
  double detectionTime_{0.0};
  double hoverStartTime_{0.0};
  double pursuitStartTime_{0.0};
  double commitStartTime_{0.0};
  double crashElapsed_{0.0};
  double crashYaw_{0.0};

  bool attackerReady_{false};
  bool targetDetected_{false};
  bool impactTriggered_{false};
  bool crashGrounded_{false};

  ignition::math::Vector3d attackerVelocityState_{0.0, 0.0, 0.0};
  ignition::math::Vector3d interceptorVelocityState_{0.0, 0.0, 0.0};

  AttackerStage attackerStage_{AttackerStage::kHold};
  InterceptorStage interceptorStage_{InterceptorStage::kStandby};
};

GZ_REGISTER_MODEL_PLUGIN(DroneInterceptPlugin)
}  // namespace gazebo
