#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class IrisAutopilotPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->targetModelName_ =
        sdf->HasElement("target_model") ? sdf->Get<std::string>("target_model") : "moving_platform";
    this->landingOffset_.X() =
        sdf->HasElement("landing_offset_x") ? sdf->Get<double>("landing_offset_x") : 0.0;
    this->landingOffset_.Y() =
        sdf->HasElement("landing_offset_y") ? sdf->Get<double>("landing_offset_y") : 0.0;
    this->landingOffset_.Z() =
        sdf->HasElement("landing_offset_z") ? sdf->Get<double>("landing_offset_z") : 1.025;

    this->takeoffDuration_ =
        sdf->HasElement("takeoff_duration") ? sdf->Get<double>("takeoff_duration") : 1.0;
    this->startupDelay_ =
        sdf->HasElement("startup_delay") ? sdf->Get<double>("startup_delay") : 0.0;
    this->takeoffHeight_ =
        sdf->HasElement("takeoff_height") ? sdf->Get<double>("takeoff_height") : 3.9;
    this->hoverDuration_ =
        sdf->HasElement("hover_duration") ? sdf->Get<double>("hover_duration") : 1.0;
    this->descentDuration_ =
        sdf->HasElement("planned_descent_duration") ? sdf->Get<double>("planned_descent_duration") : 10.0;
    this->horizontalCapturePortion_ = sdf->HasElement("horizontal_capture_portion")
                                          ? sdf->Get<double>("horizontal_capture_portion")
                                          : 0.56;
    this->verticalDescentStartPortion_ = sdf->HasElement("vertical_descent_start_portion")
                                             ? sdf->Get<double>("vertical_descent_start_portion")
                                             : 0.24;
    this->descentArcMagnitude_ = sdf->HasElement("descent_arc_magnitude")
                                     ? sdf->Get<double>("descent_arc_magnitude")
                                     : 0.82;
    this->descentArcBias_ =
        sdf->HasElement("descent_arc_bias") ? sdf->Get<double>("descent_arc_bias") : 0.08;
    this->terminalClearance_ =
        sdf->HasElement("terminal_clearance") ? sdf->Get<double>("terminal_clearance") : 0.02;
    this->tiltGainForward_ =
        sdf->HasElement("tilt_gain_forward") ? sdf->Get<double>("tilt_gain_forward") : 0.06;
    this->tiltGainLateral_ =
        sdf->HasElement("tilt_gain_lateral") ? sdf->Get<double>("tilt_gain_lateral") : 0.072;
    this->maxPitch_ = sdf->HasElement("max_pitch") ? sdf->Get<double>("max_pitch") : 0.30;
    this->maxRoll_ = sdf->HasElement("max_roll") ? sdf->Get<double>("max_roll") : 0.26;
    this->maxYawRate_ = sdf->HasElement("max_yaw_rate") ? sdf->Get<double>("max_yaw_rate") : 1.2;
    this->trailDistance_ =
        sdf->HasElement("trail_distance") ? sdf->Get<double>("trail_distance") : 2.6;
    this->trailSettlePortion_ =
        sdf->HasElement("trail_settle_portion") ? sdf->Get<double>("trail_settle_portion") : 0.26;
    this->trailReleasePortion_ =
        sdf->HasElement("trail_release_portion") ? sdf->Get<double>("trail_release_portion") : 0.72;
    this->platformYawLagTime_ =
        sdf->HasElement("platform_yaw_lag_time") ? sdf->Get<double>("platform_yaw_lag_time") : 0.9;

    this->startupDelay_ = std::max(this->startupDelay_, 0.0);
    this->horizontalCapturePortion_ = Clamp(this->horizontalCapturePortion_, 0.25, 0.9);
    this->verticalDescentStartPortion_ = Clamp(this->verticalDescentStartPortion_, 0.0, 0.85);
    this->maxYawRate_ = std::max(this->maxYawRate_, 0.05);
    this->trailDistance_ = std::max(this->trailDistance_, 0.2);
    this->trailSettlePortion_ = Clamp(this->trailSettlePortion_, 0.05, 0.6);
    this->trailReleasePortion_ =
        Clamp(this->trailReleasePortion_, this->trailSettlePortion_ + 0.05, 0.95);
    this->platformYawLagTime_ = std::max(this->platformYawLagTime_, 0.05);

    const auto initialPose = this->model_->WorldPose();
    this->takeoffOrigin_ = initialPose.Pos();
    this->hoverYaw_ = initialPose.Rot().Yaw();
    this->currentYawCommand_ = this->hoverYaw_;
    this->filteredLandingYaw_ = this->hoverYaw_;
    this->filteredLandingYawRate_ = 0.0;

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
        std::bind(&IrisAutopilotPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  struct Command
  {
    ignition::math::Vector3d position{0.0, 0.0, 0.0};
    ignition::math::Vector3d velocity{0.0, 0.0, 0.0};
    double yaw{0.0};
  };

  enum class Stage
  {
    kStartupHold,
    kTakeoff,
    kHover,
    kDescent,
    kLanded,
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

  static double BlendAngle(double from, double to, double phase)
  {
    return WrapAngle(from + SmoothBlend(phase) * WrapAngle(to - from));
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

  bool ResolveTarget()
  {
    if (!this->targetModel_)
    {
      this->targetModel_ = this->world_->ModelByName(this->targetModelName_);
    }

    return static_cast<bool>(this->targetModel_);
  }

  ignition::math::Vector3d LandingPoint() const
  {
    const auto targetPose = this->targetModel_->WorldPose();
    return targetPose.Pos() + targetPose.Rot().RotateVector(this->landingOffset_);
  }

  ignition::math::Vector3d HorizontalDirection(const ignition::math::Vector3d &velocity,
                                               const ignition::math::Quaterniond &fallbackRot) const
  {
    ignition::math::Vector3d direction(velocity.X(), velocity.Y(), 0.0);
    if (direction.Length() < 1e-6)
    {
      direction = fallbackRot.RotateVector(ignition::math::Vector3d(1.0, 0.0, 0.0));
      direction.Z() = 0.0;
    }
    if (direction.Length() < 1e-6)
    {
      return ignition::math::Vector3d(1.0, 0.0, 0.0);
    }
    direction.Normalize();
    return direction;
  }

  ignition::math::Vector3d RightDirection(const ignition::math::Vector3d &forward) const
  {
    ignition::math::Vector3d right(-forward.Y(), forward.X(), 0.0);
    if (right.Length() < 1e-6)
    {
      right = ignition::math::Vector3d(0.0, 1.0, 0.0);
    }
    right.Normalize();
    return right;
  }

  Command WorldFrameCommand(const ignition::math::Vector3d &position,
                            const ignition::math::Vector3d &velocity,
                            double yaw) const
  {
    Command command;
    command.position = position;
    command.velocity = velocity;
    command.yaw = yaw;
    return command;
  }

  Command RelativeFrameCommand(const ignition::math::Vector3d &landingPoint,
                               const ignition::math::Vector3d &targetVelocity,
                               const ignition::math::Vector3d &platformForward,
                               const ignition::math::Vector3d &platformRight,
                               double platformYawRate,
                               double longitudinal,
                               double lateral,
                               double vertical,
                               double longitudinalRate,
                               double lateralRate,
                               double verticalRate,
                               double yaw) const
  {
    const ignition::math::Vector3d dForward = platformYawRate * platformRight;
    const ignition::math::Vector3d dRight = -platformYawRate * platformForward;

    Command command;
    command.yaw = yaw;
    command.position = landingPoint + platformForward * longitudinal + platformRight * lateral +
                       ignition::math::Vector3d(0.0, 0.0, vertical);
    command.velocity = targetVelocity + dForward * longitudinal + platformForward * longitudinalRate +
                       dRight * lateral + platformRight * lateralRate +
                       ignition::math::Vector3d(0.0, 0.0, verticalRate);
    return command;
  }

  void InitializeDescent(const ignition::math::Vector3d &landingPoint,
                         const ignition::math::Vector3d &platformForward,
                         const ignition::math::Vector3d &platformRight)
  {
    const ignition::math::Vector3d offset = this->model_->WorldPose().Pos() - landingPoint;
    this->descentStartLongitudinal_ = offset.Dot(platformForward);
    this->descentStartLateral_ = offset.Dot(platformRight);
    this->descentStartVertical_ = std::max(offset.Z(), this->terminalClearance_ + 0.3);

    if (std::abs(this->descentStartLateral_) > 0.12)
    {
      this->descentCurveSign_ = this->descentStartLateral_ >= 0.0 ? 1.0 : -1.0;
    }
    else
    {
      this->descentCurveSign_ = 1.0;
    }

    this->descentInitialized_ = true;
  }

  void AnimateRotors(double dt, double thrustRatio)
  {
    thrustRatio = Clamp(thrustRatio, 0.0, 1.0);
    const double targetSpin = 160.0 + 860.0 * std::sqrt(thrustRatio);
    const double alpha = Clamp(dt / 0.03, 0.0, 1.0);
    this->rotorVisualSpeed_ += alpha * (targetSpin - this->rotorVisualSpeed_);

    for (size_t i = 0; i < this->rotorJoints_.size(); ++i)
    {
      if (!this->rotorJoints_[i])
      {
        continue;
      }
      this->rotorJoints_[i]->SetVelocity(0u, this->rotorDirections_[i] * this->rotorVisualSpeed_);
    }
  }

  Command ComputeCommand(double dt)
  {
    const auto targetPose = this->targetModel_->WorldPose();
    const auto targetVelocity = this->targetModel_->WorldLinearVel();
    const auto landingPoint = this->LandingPoint();
    const ignition::math::Vector3d platformForward(
        std::cos(this->filteredLandingYaw_), std::sin(this->filteredLandingYaw_), 0.0);
    const auto platformRight = this->RightDirection(platformForward);
    const double landingYaw = this->filteredLandingYaw_;
    const double platformYawRate = this->filteredLandingYawRate_;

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

        return this->WorldFrameCommand(
            this->takeoffOrigin_,
            ignition::math::Vector3d(0.0, 0.0, 0.0),
            this->hoverYaw_);
      }

      case Stage::kTakeoff:
      {
        this->takeoffElapsed_ += dt;
        const double phase = Clamp(this->takeoffElapsed_ / std::max(this->takeoffDuration_, 1e-3), 0.0, 1.0);
        const double blend = SmoothBlend(phase);
        const double blendRate = SmoothBlendRate(phase) / std::max(this->takeoffDuration_, 1e-3);

        if (phase >= 1.0)
        {
          this->stage_ = Stage::kHover;
          this->hoverElapsed_ = 0.0;
        }

        return this->WorldFrameCommand(
            this->takeoffOrigin_ + ignition::math::Vector3d(0.0, 0.0, blend * this->takeoffHeight_),
            ignition::math::Vector3d(0.0, 0.0, blendRate * this->takeoffHeight_),
            this->hoverYaw_);
      }

      case Stage::kHover:
      {
        this->hoverElapsed_ += dt;
        if (this->hoverElapsed_ >= this->hoverDuration_)
        {
          this->stage_ = Stage::kDescent;
          this->descentElapsed_ = 0.0;
          this->descentInitialized_ = false;
        }

        return this->WorldFrameCommand(
            this->takeoffOrigin_ + ignition::math::Vector3d(0.0, 0.0, this->takeoffHeight_),
            ignition::math::Vector3d(0.0, 0.0, 0.0),
            this->hoverYaw_);
      }

      case Stage::kDescent:
      {
        if (!this->descentInitialized_)
        {
          this->InitializeDescent(landingPoint, platformForward, platformRight);
        }

        this->descentElapsed_ += dt;
        const double phase = Clamp(this->descentElapsed_ / std::max(this->descentDuration_, 1e-3), 0.0, 1.0);

        const double horizontalPhase = Clamp(phase / std::max(this->horizontalCapturePortion_, 1e-3), 0.0, 1.0);
        const double horizontalBlend = SmoothBlend(horizontalPhase);
        const double horizontalBlendRate =
            phase < this->horizontalCapturePortion_
                ? SmoothBlendRate(horizontalPhase) /
                      std::max(this->descentDuration_ * this->horizontalCapturePortion_, 1e-3)
                : 0.0;
        const double trailSettlePhase = Clamp(phase / std::max(this->trailSettlePortion_, 1e-3), 0.0, 1.0);
        const double trailSettleBlend = SmoothBlend(trailSettlePhase);
        const double trailSettleBlendRate =
            phase < this->trailSettlePortion_
                ? SmoothBlendRate(trailSettlePhase) / std::max(this->descentDuration_ * this->trailSettlePortion_, 1e-3)
                : 0.0;
        const double trailReleaseWindow = std::max(1.0 - this->trailReleasePortion_, 1e-3);
        const double trailCapturePhase =
            Clamp((phase - this->trailReleasePortion_) / trailReleaseWindow, 0.0, 1.0);
        const double trailCaptureBlend = SmoothBlend(trailCapturePhase);
        const double trailCaptureBlendRate =
            phase > this->trailReleasePortion_ && phase < 1.0
                ? SmoothBlendRate(trailCapturePhase) / std::max(this->descentDuration_ * trailReleaseWindow, 1e-3)
                : 0.0;

        const double verticalWindow = std::max(1.0 - this->verticalDescentStartPortion_, 1e-3);
        const double verticalPhase =
            Clamp((phase - this->verticalDescentStartPortion_) / verticalWindow, 0.0, 1.0);
        const double verticalBlend = SmoothBlend(verticalPhase);
        const double verticalBlendRate =
            phase > this->verticalDescentStartPortion_ && phase < 1.0
                ? SmoothBlendRate(verticalPhase) / std::max(this->descentDuration_ * verticalWindow, 1e-3)
                : 0.0;

        const double arcScale =
            this->descentArcMagnitude_ + this->descentArcBias_ * std::min(std::abs(this->descentStartLongitudinal_), 5.0);
        const double arcEnvelope = std::sin(M_PI * horizontalPhase);
        const double arcEnvelopeRate =
            phase < this->horizontalCapturePortion_
                ? std::cos(M_PI * horizontalPhase) * M_PI /
                      std::max(this->descentDuration_ * this->horizontalCapturePortion_, 1e-3)
                : 0.0;

        const double trailLongitudinal =
            (1.0 - trailSettleBlend) * this->descentStartLongitudinal_ - trailSettleBlend * this->trailDistance_;
        const double trailLongitudinalRate =
            trailSettleBlendRate * (-this->trailDistance_ - this->descentStartLongitudinal_);
        const double longitudinal = (1.0 - trailCaptureBlend) * trailLongitudinal;
        const double lateral =
            (1.0 - horizontalBlend) * this->descentStartLateral_ +
            this->descentCurveSign_ * arcScale * arcEnvelope * (1.0 - horizontalBlend);
        const double vertical =
            this->terminalClearance_ +
            (1.0 - verticalBlend) * (this->descentStartVertical_ - this->terminalClearance_);

        const double longitudinalRate =
            (1.0 - trailCaptureBlend) * trailLongitudinalRate - trailCaptureBlendRate * trailLongitudinal;
        const double lateralRate =
            -horizontalBlendRate * this->descentStartLateral_ +
            this->descentCurveSign_ *
                arcScale * (arcEnvelopeRate * (1.0 - horizontalBlend) - arcEnvelope * horizontalBlendRate);
        const double verticalRate =
            -verticalBlendRate * (this->descentStartVertical_ - this->terminalClearance_);
        const double yawBlendPhase =
            Clamp(phase / std::max(std::min(this->horizontalCapturePortion_, 0.42), 1e-3), 0.0, 1.0);
        const double commandedYaw = BlendAngle(this->hoverYaw_, landingYaw, yawBlendPhase);

        if (phase >= 1.0)
        {
          this->stage_ = Stage::kLanded;
        }

        return this->RelativeFrameCommand(
            landingPoint,
            targetVelocity,
            platformForward,
            platformRight,
            platformYawRate,
            longitudinal,
            lateral,
            vertical,
            longitudinalRate,
            lateralRate,
            verticalRate,
            commandedYaw);
      }

      case Stage::kLanded:
      default:
      {
        return this->RelativeFrameCommand(
            landingPoint,
            targetVelocity,
            platformForward,
            platformRight,
            platformYawRate,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            landingYaw);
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

    if (!this->ResolveTarget())
    {
      return;
    }

    const auto targetVelocity = this->targetModel_->WorldLinearVel();
    const auto targetPose = this->targetModel_->WorldPose();
    const auto actualPlatformForward = this->HorizontalDirection(targetVelocity, targetPose.Rot());
    const auto actualPlatformRight = this->RightDirection(actualPlatformForward);
    const double landingYaw = std::atan2(actualPlatformForward.Y(), actualPlatformForward.X());
    if (!this->filteredYawInitialized_)
    {
      this->filteredLandingYaw_ = landingYaw;
      this->filteredLandingYawRate_ = 0.0;
      this->filteredYawInitialized_ = true;
    }
    else
    {
      const double yawAlpha = Clamp(dt / this->platformYawLagTime_, 0.0, 1.0);
      const double filteredYawStep = yawAlpha * WrapAngle(landingYaw - this->filteredLandingYaw_);
      this->filteredLandingYaw_ = WrapAngle(this->filteredLandingYaw_ + filteredYawStep);
      this->filteredLandingYawRate_ = filteredYawStep / dt;
    }
    const ignition::math::Vector3d platformForward(
        std::cos(this->filteredLandingYaw_), std::sin(this->filteredLandingYaw_), 0.0);
    const auto platformRight = this->RightDirection(platformForward);

    const auto command = this->ComputeCommand(dt);
    const ignition::math::Vector3d relativeVelocity = command.velocity - targetVelocity;
    const double forwardVelocity = relativeVelocity.Dot(platformForward);
    const double lateralVelocity = relativeVelocity.Dot(platformRight);
    const double yawError = WrapAngle(command.yaw - this->currentYawCommand_);
    const double maxYawStep = this->maxYawRate_ * dt;
    const double yawStep = Clamp(yawError, -maxYawStep, maxYawStep);
    this->currentYawCommand_ = WrapAngle(this->currentYawCommand_ + yawStep);
    const double commandedYawRate = yawStep / dt;

    double roll = 0.0;
    double pitch = 0.0;
    if (this->stage_ == Stage::kDescent)
    {
      roll = Clamp(this->tiltGainLateral_ * lateralVelocity, -this->maxRoll_, this->maxRoll_);
      pitch = Clamp(-this->tiltGainForward_ * forwardVelocity, -this->maxPitch_, this->maxPitch_);
    }

    const ignition::math::Pose3d pose(
        command.position,
        ignition::math::Quaterniond(roll, pitch, this->currentYawCommand_));

    this->model_->SetLinearVel(command.velocity);
    this->model_->SetAngularVel(ignition::math::Vector3d(0.0, 0.0, commandedYawRate));
    this->model_->SetWorldPose(pose);

    const double horizontalRelativeSpeed = std::hypot(forwardVelocity, lateralVelocity);
    double thrustRatio = 0.12;
    if (this->stage_ == Stage::kStartupHold)
    {
      thrustRatio = 0.2;
    }
    else if (this->stage_ == Stage::kTakeoff)
    {
      thrustRatio = 0.78;
    }
    else if (this->stage_ == Stage::kHover)
    {
      thrustRatio = 0.52;
    }
    else if (this->stage_ == Stage::kDescent)
    {
      thrustRatio = Clamp(0.5 + 0.02 * horizontalRelativeSpeed + 0.06 * std::abs(relativeVelocity.Z()), 0.42, 0.88);
    }
    this->AnimateRotors(dt, thrustRatio);
  }

  physics::ModelPtr model_;
  physics::ModelPtr targetModel_;
  physics::WorldPtr world_;
  std::array<physics::JointPtr, 4> rotorJoints_;
  event::ConnectionPtr updateConnection_;

  common::Time lastUpdateTime_;
  std::string targetModelName_;
  ignition::math::Vector3d landingOffset_{0.0, 0.0, 1.025};

  double takeoffDuration_{1.0};
  double startupDelay_{0.0};
  double takeoffHeight_{3.9};
  double hoverDuration_{1.0};
  double descentDuration_{10.0};
  double horizontalCapturePortion_{0.56};
  double verticalDescentStartPortion_{0.24};
  double descentArcMagnitude_{0.82};
  double descentArcBias_{0.08};
  double terminalClearance_{0.02};
  double tiltGainForward_{0.06};
  double tiltGainLateral_{0.072};
  double maxPitch_{0.30};
  double maxRoll_{0.26};
  double maxYawRate_{1.2};
  double trailDistance_{2.6};
  double trailSettlePortion_{0.26};
  double trailReleasePortion_{0.72};
  double platformYawLagTime_{0.9};

  double startupElapsed_{0.0};
  double takeoffElapsed_{0.0};
  double hoverElapsed_{0.0};
  double descentElapsed_{0.0};
  double rotorVisualSpeed_{0.0};
  double hoverYaw_{0.0};
  double currentYawCommand_{0.0};
  double filteredLandingYaw_{0.0};
  double filteredLandingYawRate_{0.0};
  double descentStartLongitudinal_{0.0};
  double descentStartLateral_{0.0};
  double descentStartVertical_{0.0};
  double descentCurveSign_{1.0};

  ignition::math::Vector3d takeoffOrigin_{0.0, 0.0, 0.0};

  bool descentInitialized_{false};
  bool filteredYawInitialized_{false};
  Stage stage_{Stage::kStartupHold};
  std::array<double, 4> rotorDirections_{1.0, 1.0, -1.0, -1.0};
};

GZ_REGISTER_MODEL_PLUGIN(IrisAutopilotPlugin)
}  // namespace gazebo
