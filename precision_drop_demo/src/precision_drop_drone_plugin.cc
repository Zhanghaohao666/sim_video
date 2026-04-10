#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <string>
#include <utility>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class PrecisionDropDronePlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->payloadModelName_ =
        sdf->HasElement("payload_model") ? sdf->Get<std::string>("payload_model") : "payload_package";
    this->targetModelName_ =
        sdf->HasElement("target_model") ? sdf->Get<std::string>("target_model") : "target_pad";

    this->payloadAttachOffset_.X() =
        sdf->HasElement("payload_offset_x") ? sdf->Get<double>("payload_offset_x") : 0.0;
    this->payloadAttachOffset_.Y() =
        sdf->HasElement("payload_offset_y") ? sdf->Get<double>("payload_offset_y") : 0.0;
    this->payloadAttachOffset_.Z() =
        sdf->HasElement("payload_offset_z") ? sdf->Get<double>("payload_offset_z") : -0.50;

    this->startupDelay_ =
        sdf->HasElement("startup_delay") ? sdf->Get<double>("startup_delay") : 1.5;
    this->takeoffDuration_ =
        sdf->HasElement("takeoff_duration") ? sdf->Get<double>("takeoff_duration") : 3.5;
    this->takeoffHeight_ =
        sdf->HasElement("takeoff_height") ? sdf->Get<double>("takeoff_height") : 5.6;
    this->hoverDuration_ =
        sdf->HasElement("hover_duration") ? sdf->Get<double>("hover_duration") : 1.5;
    this->translateDuration_ =
        sdf->HasElement("translate_duration") ? sdf->Get<double>("translate_duration") : 4.2;
    this->translateCurveDistance_ = sdf->HasElement("translate_curve_distance")
                                        ? sdf->Get<double>("translate_curve_distance")
                                        : 4.2;
    this->translateExitSpeedRatio_ = sdf->HasElement("translate_exit_speed_ratio")
                                         ? sdf->Get<double>("translate_exit_speed_ratio")
                                         : 0.58;
    this->attackSpeed_ =
        sdf->HasElement("attack_speed") ? sdf->Get<double>("attack_speed") : 5.0;
    this->attackAcceleration_ = sdf->HasElement("attack_acceleration")
                                    ? sdf->Get<double>("attack_acceleration")
                                    : 3.8;
    this->attackCurveDistance_ = sdf->HasElement("attack_curve_distance")
                                     ? sdf->Get<double>("attack_curve_distance")
                                     : 0.9;
    this->preReleaseMargin_ =
        sdf->HasElement("pre_release_margin") ? sdf->Get<double>("pre_release_margin") : 7.0;
    this->postTargetMargin_ =
        sdf->HasElement("post_target_margin") ? sdf->Get<double>("post_target_margin") : 8.0;
    this->releaseBoost_ =
        sdf->HasElement("release_boost") ? sdf->Get<double>("release_boost") : 0.0;
    this->recoveryForwardDistance_ = sdf->HasElement("recovery_forward_distance")
                                         ? sdf->Get<double>("recovery_forward_distance")
                                         : 3.0;
    this->recoveryClimb_ =
        sdf->HasElement("recovery_climb") ? sdf->Get<double>("recovery_climb") : 0.8;
    this->recoveryDuration_ =
        sdf->HasElement("recovery_duration") ? sdf->Get<double>("recovery_duration") : 3.0;
    this->dragFactor_ =
        sdf->HasElement("drag_factor") ? sdf->Get<double>("drag_factor") : 0.040;
    this->tiltGainForward_ =
        sdf->HasElement("tilt_gain_forward") ? sdf->Get<double>("tilt_gain_forward") : 0.045;
    this->tiltGainLateral_ =
        sdf->HasElement("tilt_gain_lateral") ? sdf->Get<double>("tilt_gain_lateral") : 0.060;
    this->maxPitch_ = sdf->HasElement("max_pitch") ? sdf->Get<double>("max_pitch") : 0.22;
    this->maxRoll_ = sdf->HasElement("max_roll") ? sdf->Get<double>("max_roll") : 0.18;
    this->maxYawRate_ =
        sdf->HasElement("max_yaw_rate") ? sdf->Get<double>("max_yaw_rate") : 0.75;

    this->startupDelay_ = std::max(this->startupDelay_, 0.0);
    this->takeoffDuration_ = std::max(this->takeoffDuration_, 0.5);
    this->takeoffHeight_ = std::max(this->takeoffHeight_, 1.0);
    this->hoverDuration_ = std::max(this->hoverDuration_, 0.0);
    this->translateDuration_ = std::max(this->translateDuration_, 0.5);
    this->translateCurveDistance_ = std::max(this->translateCurveDistance_, 0.0);
    this->translateExitSpeedRatio_ = Clamp(this->translateExitSpeedRatio_, 0.2, 0.95);
    this->attackSpeed_ = std::max(this->attackSpeed_, 0.5);
    this->attackAcceleration_ = std::max(this->attackAcceleration_, 0.1);
    this->attackCurveDistance_ = std::max(this->attackCurveDistance_, 0.0);
    this->preReleaseMargin_ = std::max(this->preReleaseMargin_, 0.5);
    this->postTargetMargin_ = std::max(this->postTargetMargin_, 1.0);
    this->releaseBoost_ = std::max(this->releaseBoost_, 0.0);
    this->recoveryForwardDistance_ = std::max(this->recoveryForwardDistance_, 0.0);
    this->recoveryDuration_ = std::max(this->recoveryDuration_, 0.5);
    this->dragFactor_ = std::max(this->dragFactor_, 0.0);
    this->maxYawRate_ = std::max(this->maxYawRate_, 0.1);

    const auto initialPose = this->model_->WorldPose();
    this->takeoffOrigin_ = initialPose.Pos();
    this->initialYaw_ = initialPose.Rot().Yaw();
    this->currentYawCommand_ = this->initialYaw_;

    for (const auto &link : this->model_->GetLinks())
    {
      link->SetGravityMode(false);
      link->SetKinematic(true);
    }

    for (size_t i = 0; i < this->rotorJoints_.size(); ++i)
    {
      const auto joint = this->model_->GetJoint("rotor_" + std::to_string(i) + "_joint");
      this->rotorJoints_[i] = joint;
      if (joint)
      {
        joint->SetParam("fmax", 0u, 3.0);
      }
    }

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&PrecisionDropDronePlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  struct Command
  {
    ignition::math::Vector3d position{0.0, 0.0, 0.0};
    ignition::math::Vector3d velocity{0.0, 0.0, 0.0};
    double yaw{0.0};
  };

  struct BallisticSolution
  {
    bool valid{false};
    double range{0.0};
    double flightTime{0.0};
  };

  enum class Stage
  {
    kStartupHold,
    kTakeoff,
    kHover,
    kTranslateToIngress,
    kAttackRun,
    kRecovery,
    kComplete,
  };

  static double Clamp(double value, double lower, double upper)
  {
    return std::max(lower, std::min(value, upper));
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

  static double SmoothBlend(double phase)
  {
    phase = Clamp(phase, 0.0, 1.0);
    return phase * phase * phase * (phase * (phase * 6.0 - 15.0) + 10.0);
  }

  static double SmoothBlendRate(double phase)
  {
    phase = Clamp(phase, 0.0, 1.0);
    return 30.0 * phase * phase * (phase - 1.0) * (phase - 1.0);
  }

  static double ArcBlend(double phase)
  {
    phase = Clamp(phase, 0.0, 1.0);
    const double sine = std::sin(M_PI * phase);
    return sine * sine;
  }

  static double ArcBlendRate(double phase)
  {
    phase = Clamp(phase, 0.0, 1.0);
    return M_PI * std::sin(2.0 * M_PI * phase);
  }

  static double BlendAngle(double from, double to, double phase)
  {
    return WrapAngle(from + SmoothBlend(phase) * WrapAngle(to - from));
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

  static ignition::math::Vector3d HermitePosition(const ignition::math::Vector3d &startPosition,
                                                  const ignition::math::Vector3d &endPosition,
                                                  const ignition::math::Vector3d &startVelocity,
                                                  const ignition::math::Vector3d &endVelocity,
                                                  double phase,
                                                  double duration)
  {
    phase = Clamp(phase, 0.0, 1.0);
    duration = std::max(duration, 1e-3);

    const double phase2 = phase * phase;
    const double phase3 = phase2 * phase;
    const double h00 = 2.0 * phase3 - 3.0 * phase2 + 1.0;
    const double h10 = phase3 - 2.0 * phase2 + phase;
    const double h01 = -2.0 * phase3 + 3.0 * phase2;
    const double h11 = phase3 - phase2;

    return startPosition * h00 +
           startVelocity * (duration * h10) +
           endPosition * h01 +
           endVelocity * (duration * h11);
  }

  static ignition::math::Vector3d HermiteVelocity(const ignition::math::Vector3d &startPosition,
                                                  const ignition::math::Vector3d &endPosition,
                                                  const ignition::math::Vector3d &startVelocity,
                                                  const ignition::math::Vector3d &endVelocity,
                                                  double phase,
                                                  double duration)
  {
    phase = Clamp(phase, 0.0, 1.0);
    duration = std::max(duration, 1e-3);

    const double phase2 = phase * phase;
    const double dh00 = 6.0 * phase2 - 6.0 * phase;
    const double dh10 = 3.0 * phase2 - 4.0 * phase + 1.0;
    const double dh01 = -6.0 * phase2 + 6.0 * phase;
    const double dh11 = 3.0 * phase2 - 2.0 * phase;

    return startPosition * (dh00 / duration) +
           endPosition * (dh01 / duration) +
           startVelocity * dh10 +
           endVelocity * dh11;
  }

  static double HeadingFromVelocity(const ignition::math::Vector3d &velocity, double fallbackYaw)
  {
    const ignition::math::Vector3d horizontalVelocity(velocity.X(), velocity.Y(), 0.0);
    if (horizontalVelocity.Length() < 1e-5)
    {
      return fallbackYaw;
    }
    return std::atan2(horizontalVelocity.Y(), horizontalVelocity.X());
  }

  bool ResolveReferences()
  {
    if (!this->targetModel_)
    {
      this->targetModel_ = this->world_->ModelByName(this->targetModelName_);
    }
    if (!this->payloadModel_)
    {
      this->payloadModel_ = this->world_->ModelByName(this->payloadModelName_);
    }
    if (this->targetModel_ && !this->targetMetricsReady_)
    {
      this->targetMetricsReady_ = this->ComputeTargetMetrics();
    }
    if (this->payloadModel_ && !this->payloadReady_)
    {
      this->payloadReady_ = this->ConfigurePayload();
    }
    if (this->targetMetricsReady_ && this->payloadReady_ && !this->dropPlanReady_)
    {
      this->dropPlanReady_ = this->ComputeDropPlan();
    }

    return this->targetMetricsReady_ && this->payloadReady_ && this->dropPlanReady_;
  }

  bool ComputeTargetMetrics()
  {
    physics::LinkPtr targetLink = this->targetModel_->GetLink("pad_link");
    if (!targetLink && !this->targetModel_->GetLinks().empty())
    {
      targetLink = this->targetModel_->GetLinks().front();
    }
    if (!targetLink)
    {
      return false;
    }

    const auto bbox = targetLink->CollisionBoundingBox();
    if (bbox.Size().X() < 1e-3 || bbox.Size().Y() < 1e-3)
    {
      return false;
    }

    const auto center = bbox.Center();
    this->targetCenter_ = ignition::math::Vector3d(center.X(), center.Y(), bbox.Max().Z());
    this->targetSurfaceZ_ = bbox.Max().Z();
    this->targetRadius_ = 0.25 * (bbox.Size().X() + bbox.Size().Y());
    return this->targetRadius_ > 0.05;
  }

  bool ConfigurePayload()
  {
    this->payloadLink_ = this->payloadModel_->GetLink("base_link");
    if (!this->payloadLink_ && !this->payloadModel_->GetLinks().empty())
    {
      this->payloadLink_ = this->payloadModel_->GetLinks().front();
    }
    if (!this->payloadLink_)
    {
      return false;
    }

    const auto bbox = this->payloadLink_->CollisionBoundingBox();
    if (bbox.Size().Z() < 1e-3)
    {
      return false;
    }

    this->payloadHalfHeight_ = std::max(0.5 * bbox.Size().Z(), 0.05);
    if (this->payloadLink_->GetInertial())
    {
      this->payloadMass_ = std::max(this->payloadLink_->GetInertial()->Mass(), 0.05);
    }

    this->SetPayloadAttached(true);
    return true;
  }

  void SetPayloadAttached(bool attached)
  {
    if (!this->payloadModel_)
    {
      return;
    }

    for (const auto &link : this->payloadModel_->GetLinks())
    {
      link->SetGravityMode(!attached);
      link->SetKinematic(attached);
    }
  }

  BallisticSolution SimulateBallistics(double horizontalSpeed, double releaseHeight) const
  {
    BallisticSolution solution;
    if (horizontalSpeed <= 1e-6 || releaseHeight <= 1e-6)
    {
      return solution;
    }

    const double dt = 0.001;
    const ignition::math::Vector3d gravity(0.0, 0.0, this->world_->Gravity().Z());
    ignition::math::Vector3d position(0.0, 0.0, releaseHeight);
    ignition::math::Vector3d velocity(horizontalSpeed, 0.0, 0.0);
    ignition::math::Vector3d previousPosition = position;

    double time = 0.0;
    for (int step = 0; step < 40000; ++step)
    {
      previousPosition = position;

      const double speed = velocity.Length();
      const ignition::math::Vector3d dragAcceleration =
          speed > 1e-6 ? (-this->dragFactor_ * speed * velocity) : ignition::math::Vector3d::Zero;
      const ignition::math::Vector3d acceleration = gravity + dragAcceleration;

      velocity += acceleration * dt;
      position += velocity * dt;
      time += dt;

      if (position.Z() <= 0.0)
      {
        const double segment = previousPosition.Z() - position.Z();
        const double alpha = segment > 1e-6 ? previousPosition.Z() / segment : 0.0;
        solution.valid = true;
        solution.range = previousPosition.X() + alpha * (position.X() - previousPosition.X());
        solution.flightTime = time - dt + alpha * dt;
        return solution;
      }
    }

    return solution;
  }

  bool ComputeDropPlan()
  {
    this->attackAltitude_ = this->takeoffOrigin_.Z() + this->takeoffHeight_;
    this->hoverPoint_ = ignition::math::Vector3d(
        this->takeoffOrigin_.X(), this->takeoffOrigin_.Y(), this->attackAltitude_);

    ignition::math::Vector3d direction(
        this->targetCenter_.X() - this->takeoffOrigin_.X(),
        this->targetCenter_.Y() - this->takeoffOrigin_.Y(),
        0.0);
    if (direction.Length() < 1e-6)
    {
      direction = ignition::math::Vector3d(1.0, 0.0, 0.0);
    }
    direction.Normalize();

    this->attackDirection_ = direction;
    this->attackRight_ = RightDirection(this->attackDirection_);
    this->attackYaw_ = std::atan2(this->attackDirection_.Y(), this->attackDirection_.X());
    this->curveSign_ = WrapAngle(this->attackYaw_ - this->initialYaw_) >= 0.0 ? 1.0 : -1.0;

    const double releasePayloadCenterZ = this->attackAltitude_ + this->payloadAttachOffset_.Z();
    const double impactPlaneZ = this->targetSurfaceZ_ + this->payloadHalfHeight_;
    const double releaseHeight = releasePayloadCenterZ - impactPlaneZ;
    if (releaseHeight <= 0.1)
    {
      gzwarn << "[precision_drop] Release height is too small to compute a valid drop plan.\n";
      return false;
    }

    const double releaseSpeed = this->attackSpeed_ + this->releaseBoost_;
    const auto solution = this->SimulateBallistics(releaseSpeed, releaseHeight);
    if (!solution.valid)
    {
      gzwarn << "[precision_drop] Failed to compute a ballistic release distance.\n";
      return false;
    }

    this->releaseDistance_ = solution.range;
    this->plannedFlightTime_ = solution.flightTime;

    const ignition::math::Vector3d targetAbove(
        this->targetCenter_.X(), this->targetCenter_.Y(), this->attackAltitude_);
    this->releasePoint_ = targetAbove - this->attackDirection_ * this->releaseDistance_;
    this->ingressPoint_ = this->releasePoint_ - this->attackDirection_ * this->preReleaseMargin_;
    this->egressPoint_ = targetAbove + this->attackDirection_ * this->postTargetMargin_;
    this->recoveryPoint_ = this->egressPoint_ +
                           this->attackDirection_ * this->recoveryForwardDistance_ +
                           ignition::math::Vector3d(0.0, 0.0, this->recoveryClimb_);

    this->attackPathDistance_ =
        this->preReleaseMargin_ + this->releaseDistance_ + this->postTargetMargin_;
    this->translateExitSpeed_ = this->ComputeTranslateExitSpeed();
    this->attackDistanceTravelled_ = 0.0;
    this->attackCurrentSpeed_ = this->translateExitSpeed_;

    gzmsg << "[precision_drop] Planned attack speed: " << this->attackSpeed_
          << " m/s, release boost: " << this->releaseBoost_
          << " m/s, release distance: " << this->releaseDistance_
          << " m, predicted flight time: " << this->plannedFlightTime_
          << " s, target radius: " << this->targetRadius_
          << " m, ingress exit speed: " << this->translateExitSpeed_
          << " m/s, attack acceleration: " << this->attackAcceleration_ << " m/s^2.\n";

    return true;
  }

  Command HoldCommand(const ignition::math::Vector3d &position, double yaw) const
  {
    Command command;
    command.position = position;
    command.velocity = ignition::math::Vector3d::Zero;
    command.yaw = yaw;
    return command;
  }

  Command InterpolateCommand(const ignition::math::Vector3d &startPosition,
                             const ignition::math::Vector3d &endPosition,
                             double startYaw,
                             double endYaw,
                             double elapsed,
                             double duration) const
  {
    const double phase = Clamp(elapsed / std::max(duration, 1e-3), 0.0, 1.0);
    const double blend = SmoothBlend(phase);
    const double blendRate = SmoothBlendRate(phase) / std::max(duration, 1e-3);

    Command command;
    command.position = startPosition + (endPosition - startPosition) * blend;
    command.velocity = (endPosition - startPosition) * blendRate;
    command.yaw = BlendAngle(startYaw, endYaw, phase);
    return command;
  }

  ignition::math::Vector3d TranslateCurvePosition(double phase, double endSpeed) const
  {
    const auto basePosition = HermitePosition(
        this->hoverPoint_,
        this->ingressPoint_,
        ignition::math::Vector3d::Zero,
        this->attackDirection_ * endSpeed,
        phase,
        this->translateDuration_);
    const double lateralOffset = this->curveSign_ * this->translateCurveDistance_ * ArcBlend(phase);
    return basePosition + this->attackRight_ * lateralOffset;
  }

  ignition::math::Vector3d TranslateCurveVelocity(double phase, double endSpeed) const
  {
    const auto baseVelocity = HermiteVelocity(
        this->hoverPoint_,
        this->ingressPoint_,
        ignition::math::Vector3d::Zero,
        this->attackDirection_ * endSpeed,
        phase,
        this->translateDuration_);
    const double lateralVelocity =
        this->curveSign_ * this->translateCurveDistance_ * ArcBlendRate(phase) /
        std::max(this->translateDuration_, 1e-3);
    return baseVelocity + this->attackRight_ * lateralVelocity;
  }

  double EstimateTranslatePathLength(double endSpeed) const
  {
    constexpr int kSamples = 48;
    double length = 0.0;
    ignition::math::Vector3d previous = this->TranslateCurvePosition(0.0, endSpeed);
    for (int sample = 1; sample <= kSamples; ++sample)
    {
      const double phase = static_cast<double>(sample) / static_cast<double>(kSamples);
      const auto current = this->TranslateCurvePosition(phase, endSpeed);
      length += (current - previous).Length();
      previous = current;
    }
    return length;
  }

  double ComputeTranslateExitSpeed() const
  {
    double candidateSpeed = this->attackSpeed_ * this->translateExitSpeedRatio_;
    for (int iteration = 0; iteration < 2; ++iteration)
    {
      const double pathLength = std::max(this->EstimateTranslatePathLength(candidateSpeed), 0.1);
      const double feasibleSpeed = 1.85 * pathLength / std::max(this->translateDuration_, 1e-3);
      candidateSpeed = std::min(candidateSpeed, feasibleSpeed);
    }
    return Clamp(candidateSpeed, 1.0, this->attackSpeed_);
  }

  Command CurvedTranslateCommand(double elapsed) const
  {
    const double phase = Clamp(elapsed / std::max(this->translateDuration_, 1e-3), 0.0, 1.0);

    Command command;
    command.position = this->TranslateCurvePosition(phase, this->translateExitSpeed_);
    command.velocity = this->TranslateCurveVelocity(phase, this->translateExitSpeed_);
    command.yaw = HeadingFromVelocity(
        command.velocity,
        BlendAngle(this->initialYaw_, this->attackYaw_, phase));
    return command;
  }

  double AttackLateralOffset(double alongTrackDistance) const
  {
    if (this->attackCurveDistance_ <= 1e-6 || this->preReleaseMargin_ <= 1e-6 ||
        alongTrackDistance <= 0.0 || alongTrackDistance >= this->preReleaseMargin_)
    {
      return 0.0;
    }

    const double phase = Clamp(alongTrackDistance / this->preReleaseMargin_, 0.0, 1.0);
    return this->curveSign_ * this->attackCurveDistance_ * ArcBlend(phase);
  }

  double AttackLateralSlope(double alongTrackDistance) const
  {
    if (this->attackCurveDistance_ <= 1e-6 || this->preReleaseMargin_ <= 1e-6 ||
        alongTrackDistance <= 0.0 || alongTrackDistance >= this->preReleaseMargin_)
    {
      return 0.0;
    }

    const double phase = Clamp(alongTrackDistance / this->preReleaseMargin_, 0.0, 1.0);
    return this->curveSign_ * this->attackCurveDistance_ * ArcBlendRate(phase) /
           this->preReleaseMargin_;
  }

  Command AttackRunCommand(double dt)
  {
    this->attackCurrentSpeed_ = Clamp(
        this->attackCurrentSpeed_ + this->attackAcceleration_ * std::max(dt, 0.0),
        0.0,
        this->attackSpeed_);
    this->attackDistanceTravelled_ = std::min(
        this->attackDistanceTravelled_ + this->attackCurrentSpeed_ * std::max(dt, 0.0),
        this->attackPathDistance_);

    const double alongTrackDistance = this->attackDistanceTravelled_;
    const double lateralOffset = this->AttackLateralOffset(alongTrackDistance);
    const double lateralSlope = this->AttackLateralSlope(alongTrackDistance);

    Command command;
    command.position = this->ingressPoint_ +
                       this->attackDirection_ * alongTrackDistance +
                       this->attackRight_ * lateralOffset;
    command.velocity = this->attackDirection_ * this->attackCurrentSpeed_ +
                       this->attackRight_ * (lateralSlope * this->attackCurrentSpeed_);
    command.yaw = HeadingFromVelocity(command.velocity, this->attackYaw_);
    return command;
  }

  Command ComputeCommand(double dt)
  {
    switch (this->stage_)
    {
      case Stage::kStartupHold:
      {
        this->startupElapsed_ += dt;
        if (this->startupElapsed_ >= this->startupDelay_)
        {
          this->stage_ = Stage::kTakeoff;
          this->takeoffElapsed_ = 0.0;
        }
        return this->HoldCommand(this->takeoffOrigin_, this->initialYaw_);
      }

      case Stage::kTakeoff:
      {
        this->takeoffElapsed_ += dt;
        if (this->takeoffElapsed_ >= this->takeoffDuration_)
        {
          this->stage_ = Stage::kHover;
          this->hoverElapsed_ = 0.0;
        }
        return this->InterpolateCommand(
            this->takeoffOrigin_,
            this->hoverPoint_,
            this->initialYaw_,
            this->initialYaw_,
            this->takeoffElapsed_,
            this->takeoffDuration_);
      }

      case Stage::kHover:
      {
        this->hoverElapsed_ += dt;
        if (this->hoverElapsed_ >= this->hoverDuration_)
        {
          this->stage_ = Stage::kTranslateToIngress;
          this->translateElapsed_ = 0.0;
        }
        return this->HoldCommand(this->hoverPoint_, this->initialYaw_);
      }

      case Stage::kTranslateToIngress:
      {
        this->translateElapsed_ += dt;
        const double elapsed = std::min(this->translateElapsed_, this->translateDuration_);
        const Command command = this->CurvedTranslateCommand(elapsed);
        if (this->translateElapsed_ >= this->translateDuration_)
        {
          this->stage_ = Stage::kAttackRun;
          this->attackDistanceTravelled_ = 0.0;
          this->attackCurrentSpeed_ = this->translateExitSpeed_;
        }
        return command;
      }

      case Stage::kAttackRun:
      {
        Command command = this->AttackRunCommand(dt);
        if (this->attackDistanceTravelled_ >= this->attackPathDistance_)
        {
          this->stage_ = Stage::kRecovery;
          this->recoveryElapsed_ = 0.0;
        }
        return command;
      }

      case Stage::kRecovery:
      {
        this->recoveryElapsed_ += dt;
        if (this->recoveryElapsed_ >= this->recoveryDuration_)
        {
          this->stage_ = Stage::kComplete;
        }
        return this->InterpolateCommand(
            this->egressPoint_,
            this->recoveryPoint_,
            this->attackYaw_,
            this->attackYaw_,
            this->recoveryElapsed_,
            this->recoveryDuration_);
      }

      case Stage::kComplete:
      default:
      {
        return this->HoldCommand(this->recoveryPoint_, this->attackYaw_);
      }
    }
  }

  ignition::math::Pose3d PayloadPoseFromDrone(const ignition::math::Pose3d &dronePose) const
  {
    return ignition::math::Pose3d(
        dronePose.Pos() + dronePose.Rot().RotateVector(this->payloadAttachOffset_),
        dronePose.Rot());
  }

  ignition::math::Vector3d PayloadVelocityFromDrone(const ignition::math::Pose3d &dronePose,
                                                    const ignition::math::Vector3d &droneVelocity,
                                                    const ignition::math::Vector3d &droneAngularVelocity,
                                                    double forwardBoost) const
  {
    const ignition::math::Vector3d offset = dronePose.Rot().RotateVector(this->payloadAttachOffset_);
    return droneVelocity + droneAngularVelocity.Cross(offset) +
           this->attackDirection_ * forwardBoost;
  }

  void AttachPayloadToDrone(const ignition::math::Pose3d &dronePose,
                            const ignition::math::Vector3d &droneVelocity,
                            const ignition::math::Vector3d &droneAngularVelocity)
  {
    if (!this->payloadModel_)
    {
      return;
    }

    const auto payloadPose = this->PayloadPoseFromDrone(dronePose);
    const auto payloadVelocity =
        this->PayloadVelocityFromDrone(dronePose, droneVelocity, droneAngularVelocity, 0.0);

    this->payloadModel_->SetWorldPose(payloadPose);
    this->payloadModel_->SetLinearVel(payloadVelocity);
    this->payloadModel_->SetAngularVel(droneAngularVelocity);
  }

  void ReleasePayload(const ignition::math::Pose3d &dronePose,
                      const ignition::math::Vector3d &droneVelocity,
                      const ignition::math::Vector3d &droneAngularVelocity,
                      const common::Time &simTime)
  {
    if (!this->payloadModel_ || this->payloadReleased_)
    {
      return;
    }

    const auto payloadPose = this->PayloadPoseFromDrone(dronePose);
    const auto payloadVelocity =
        this->PayloadVelocityFromDrone(
            dronePose, droneVelocity, droneAngularVelocity, this->releaseBoost_);

    this->payloadModel_->SetWorldPose(payloadPose);
    this->payloadModel_->SetLinearVel(payloadVelocity);
    this->payloadModel_->SetAngularVel(droneAngularVelocity);
    this->SetPayloadAttached(false);
    this->payloadReleased_ = true;

    gzmsg << "[precision_drop] Release at t=" << simTime.Double()
          << " s, payload center=(" << payloadPose.Pos().X() << ", "
          << payloadPose.Pos().Y() << ", " << payloadPose.Pos().Z()
          << "), speed=" << payloadVelocity.Length() << " m/s.\n";
  }

  void AnimateRotors(double dt, double thrustRatio)
  {
    thrustRatio = Clamp(thrustRatio, 0.0, 1.0);
    const double targetSpin = 180.0 + 820.0 * std::sqrt(thrustRatio);
    const double alpha = Clamp(dt / 0.03, 0.0, 1.0);
    this->rotorVisualSpeed_ += alpha * (targetSpin - this->rotorVisualSpeed_);

    for (size_t i = 0; i < this->rotorJoints_.size(); ++i)
    {
      if (this->rotorJoints_[i])
      {
        this->rotorJoints_[i]->SetVelocity(0u, this->rotorDirections_[i] * this->rotorVisualSpeed_);
      }
    }
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double dt = (info.simTime - this->lastUpdateTime_).Double();
    if (dt <= 0.0)
    {
      return;
    }
    this->lastUpdateTime_ = info.simTime;

    if (!this->ResolveReferences())
    {
      return;
    }

    const auto command = this->ComputeCommand(dt);
    const double yawError = WrapAngle(command.yaw - this->currentYawCommand_);
    const double yawStep = Clamp(yawError, -this->maxYawRate_ * dt, this->maxYawRate_ * dt);
    this->currentYawCommand_ = WrapAngle(this->currentYawCommand_ + yawStep);
    const double commandedYawRate = yawStep / dt;

    const ignition::math::Vector3d bodyForward(
        std::cos(this->currentYawCommand_), std::sin(this->currentYawCommand_), 0.0);
    const ignition::math::Vector3d bodyRight = RightDirection(bodyForward);
    const double forwardSpeed = command.velocity.Dot(bodyForward);
    const double lateralSpeed = command.velocity.Dot(bodyRight);

    const double pitch = Clamp(-this->tiltGainForward_ * forwardSpeed, -this->maxPitch_, this->maxPitch_);
    const double roll = Clamp(this->tiltGainLateral_ * lateralSpeed, -this->maxRoll_, this->maxRoll_);

    const ignition::math::Pose3d dronePose(
        command.position,
        ignition::math::Quaterniond(roll, pitch, this->currentYawCommand_));
    const ignition::math::Vector3d droneAngularVelocity(0.0, 0.0, commandedYawRate);

    this->model_->SetLinearVel(command.velocity);
    this->model_->SetAngularVel(droneAngularVelocity);
    this->model_->SetWorldPose(dronePose);

    if (!this->payloadReleased_)
    {
      if (this->stage_ == Stage::kAttackRun && this->attackDistanceTravelled_ >= this->preReleaseMargin_)
      {
        this->ReleasePayload(dronePose, command.velocity, droneAngularVelocity, info.simTime);
      }
      else
      {
        this->AttachPayloadToDrone(dronePose, command.velocity, droneAngularVelocity);
      }
    }

    double thrustRatio = 0.24;
    switch (this->stage_)
    {
      case Stage::kStartupHold:
        thrustRatio = 0.28;
        break;
      case Stage::kTakeoff:
        thrustRatio = 0.80;
        break;
      case Stage::kHover:
        thrustRatio = 0.56;
        break;
      case Stage::kTranslateToIngress:
        thrustRatio = 0.64;
        break;
      case Stage::kAttackRun:
        thrustRatio = 0.70;
        break;
      case Stage::kRecovery:
      case Stage::kComplete:
      default:
        thrustRatio = 0.52;
        break;
    }
    this->AnimateRotors(dt, thrustRatio);
  }

  physics::ModelPtr model_;
  physics::ModelPtr payloadModel_;
  physics::ModelPtr targetModel_;
  physics::WorldPtr world_;
  physics::LinkPtr payloadLink_;
  event::ConnectionPtr updateConnection_;
  std::array<physics::JointPtr, 4> rotorJoints_;

  common::Time lastUpdateTime_;

  std::string payloadModelName_;
  std::string targetModelName_;

  ignition::math::Vector3d takeoffOrigin_{0.0, 0.0, 0.0};
  ignition::math::Vector3d payloadAttachOffset_{0.0, 0.0, -0.50};
  ignition::math::Vector3d targetCenter_{0.0, 0.0, 0.0};
  ignition::math::Vector3d hoverPoint_{0.0, 0.0, 0.0};
  ignition::math::Vector3d attackDirection_{1.0, 0.0, 0.0};
  ignition::math::Vector3d attackRight_{0.0, 1.0, 0.0};
  ignition::math::Vector3d ingressPoint_{0.0, 0.0, 0.0};
  ignition::math::Vector3d releasePoint_{0.0, 0.0, 0.0};
  ignition::math::Vector3d egressPoint_{0.0, 0.0, 0.0};
  ignition::math::Vector3d recoveryPoint_{0.0, 0.0, 0.0};

  double startupDelay_{1.5};
  double takeoffDuration_{3.5};
  double takeoffHeight_{5.6};
  double hoverDuration_{1.5};
  double translateDuration_{4.2};
  double translateCurveDistance_{4.2};
  double translateExitSpeedRatio_{0.58};
  double attackSpeed_{5.0};
  double attackAcceleration_{3.8};
  double attackCurveDistance_{0.9};
  double preReleaseMargin_{7.0};
  double postTargetMargin_{8.0};
  double releaseBoost_{0.0};
  double recoveryForwardDistance_{3.0};
  double recoveryClimb_{0.8};
  double recoveryDuration_{3.0};
  double dragFactor_{0.040};
  double tiltGainForward_{0.045};
  double tiltGainLateral_{0.060};
  double maxPitch_{0.22};
  double maxRoll_{0.18};
  double maxYawRate_{0.75};

  double targetSurfaceZ_{0.0};
  double targetRadius_{1.0};
  double payloadHalfHeight_{0.07};
  double payloadMass_{0.35};
  double initialYaw_{0.0};
  double currentYawCommand_{0.0};
  double attackYaw_{0.0};
  double attackAltitude_{0.0};
  double releaseDistance_{0.0};
  double plannedFlightTime_{0.0};
  double attackPathDistance_{0.0};
  double translateExitSpeed_{0.0};
  double attackDistanceTravelled_{0.0};
  double attackCurrentSpeed_{0.0};
  double startupElapsed_{0.0};
  double takeoffElapsed_{0.0};
  double hoverElapsed_{0.0};
  double translateElapsed_{0.0};
  double recoveryElapsed_{0.0};
  double rotorVisualSpeed_{0.0};
  double curveSign_{1.0};

  bool targetMetricsReady_{false};
  bool payloadReady_{false};
  bool dropPlanReady_{false};
  bool payloadReleased_{false};

  Stage stage_{Stage::kStartupHold};
  std::array<double, 4> rotorDirections_{1.0, 1.0, -1.0, -1.0};
};

GZ_REGISTER_MODEL_PLUGIN(PrecisionDropDronePlugin)
}  // namespace gazebo
