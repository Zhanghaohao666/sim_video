#include <algorithm>
#include <cmath>
#include <functional>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class DroneLandingPlugin : public ModelPlugin
{
public:
  static constexpr double kPi = 3.14159265358979323846;

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->targetModelName_ =
        sdf->HasElement("target_model") ? sdf->Get<std::string>("target_model") : "moving_car";
    this->landingOffset_.X() = sdf->HasElement("pad_offset_x") ? sdf->Get<double>("pad_offset_x") : 0.0;
    this->landingOffset_.Y() = sdf->HasElement("pad_offset_y") ? sdf->Get<double>("pad_offset_y") : 0.0;
    this->landingOffset_.Z() = sdf->HasElement("pad_offset_z") ? sdf->Get<double>("pad_offset_z") : 0.72;
    this->trackingHeight_ = sdf->HasElement("tracking_height") ? sdf->Get<double>("tracking_height") : 4.0;
    this->lockRadius_ = sdf->HasElement("lock_radius") ? sdf->Get<double>("lock_radius") : 0.35;
    this->touchdownTolerance_ =
        sdf->HasElement("touchdown_tolerance") ? sdf->Get<double>("touchdown_tolerance") : 0.05;
    this->horizontalSpeed_ = sdf->HasElement("horizontal_speed") ? sdf->Get<double>("horizontal_speed") : 3.0;
    this->verticalSpeed_ = sdf->HasElement("vertical_speed") ? sdf->Get<double>("vertical_speed") : 1.3;
    this->descentRate_ = sdf->HasElement("descent_rate") ? sdf->Get<double>("descent_rate") : 0.42;

    for (const auto &link : this->model_->GetLinks())
    {
      link->SetGravityMode(false);
      link->SetKinematic(true);
    }

    this->currentLandingZ_ = this->model_->WorldPose().Pos().Z();

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&DroneLandingPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  static double Clamp(double value, double lower, double upper)
  {
    return std::max(lower, std::min(value, upper));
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

  ignition::math::Pose3d TargetPose()
  {
    if (!this->targetModel_)
    {
      this->targetModel_ = this->world_->ModelByName(this->targetModelName_);
    }

    if (!this->targetModel_)
    {
      return ignition::math::Pose3d::Zero;
    }

    const auto targetPose = this->targetModel_->WorldPose();
    const auto landingPoint = targetPose.Pos() + targetPose.Rot().RotateVector(this->landingOffset_);
    return ignition::math::Pose3d(landingPoint, targetPose.Rot());
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double dt = (info.simTime - this->lastUpdateTime_).Double();
    if (dt <= 0.0)
    {
      return;
    }
    this->lastUpdateTime_ = info.simTime;

    if (!this->targetModel_)
    {
      this->targetModel_ = this->world_->ModelByName(this->targetModelName_);
      if (!this->targetModel_)
      {
        return;
      }
    }

    const auto currentPose = this->model_->WorldPose();
    const auto targetPose = this->TargetPose();
    ignition::math::Vector3d desiredPosition = targetPose.Pos();

    const ignition::math::Vector2d horizontalError(
        desiredPosition.X() - currentPose.Pos().X(),
        desiredPosition.Y() - currentPose.Pos().Y());

    const double horizontalDistance = horizontalError.Length();

    if (!this->descentStarted_)
    {
      desiredPosition.Z() += this->trackingHeight_;
      if (horizontalDistance < this->lockRadius_)
      {
        this->descentStarted_ = true;
        this->currentLandingZ_ = currentPose.Pos().Z();
      }
    }

    if (this->descentStarted_ && !this->landed_)
    {
      this->currentLandingZ_ =
          std::max(targetPose.Pos().Z(), this->currentLandingZ_ - this->descentRate_ * dt);
      desiredPosition.Z() = this->currentLandingZ_;
    }

    if (this->landed_)
    {
      desiredPosition = targetPose.Pos();
    }

    ignition::math::Vector3d delta = desiredPosition - currentPose.Pos();
    ignition::math::Vector3d step = delta;

    const double xyDistance = ignition::math::Vector2d(delta.X(), delta.Y()).Length();
    const double maxHorizontalStep = this->horizontalSpeed_ * dt;
    if (xyDistance > maxHorizontalStep && xyDistance > 1e-6)
    {
      step.X() *= maxHorizontalStep / xyDistance;
      step.Y() *= maxHorizontalStep / xyDistance;
    }

    const double maxVerticalStep = this->verticalSpeed_ * dt;
    step.Z() = Clamp(step.Z(), -maxVerticalStep, maxVerticalStep);

    ignition::math::Vector3d nextPosition = currentPose.Pos() + step;
    const ignition::math::Vector2d touchdownError(
        targetPose.Pos().X() - nextPosition.X(),
        targetPose.Pos().Y() - nextPosition.Y());

    if (this->descentStarted_ && !this->landed_ &&
        touchdownError.Length() < this->touchdownTolerance_ &&
        std::abs(targetPose.Pos().Z() - nextPosition.Z()) < this->touchdownTolerance_)
    {
      this->landed_ = true;
      nextPosition = targetPose.Pos();
    }

    const auto commandedVelocity = (nextPosition - currentPose.Pos()) / dt;
    const double yaw = this->targetModel_->WorldPose().Rot().Yaw();

    double roll = 0.0;
    double pitch = 0.0;
    if (!this->landed_)
    {
      roll = Clamp(0.06 * commandedVelocity.Y(), -0.18, 0.18);
      pitch = Clamp(-0.06 * commandedVelocity.X(), -0.18, 0.18);
    }

    const ignition::math::Quaterniond orientation(roll, pitch, WrapAngle(yaw));
    this->model_->SetLinearVel(commandedVelocity);
    this->model_->SetAngularVel(ignition::math::Vector3d::Zero);
    this->model_->SetWorldPose(ignition::math::Pose3d(nextPosition, orientation));
  }

  physics::ModelPtr model_;
  physics::ModelPtr targetModel_;
  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;

  common::Time lastUpdateTime_;
  std::string targetModelName_;
  ignition::math::Vector3d landingOffset_{0.0, 0.0, 0.72};

  double trackingHeight_{4.0};
  double lockRadius_{0.35};
  double touchdownTolerance_{0.05};
  double horizontalSpeed_{3.0};
  double verticalSpeed_{1.3};
  double descentRate_{0.42};
  double currentLandingZ_{0.0};

  bool descentStarted_{false};
  bool landed_{false};
};

GZ_REGISTER_MODEL_PLUGIN(DroneLandingPlugin)
}  // namespace gazebo
