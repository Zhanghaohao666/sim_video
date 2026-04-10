#include <cmath>
#include <functional>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class PlatformMotionPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->basePose_ = this->model_->WorldPose();
    this->lastUpdateTime_ = this->world_->SimTime();
    this->lastYaw_ = this->basePose_.Rot().Yaw();

    this->ampX_ = sdf->HasElement("amp_x") ? sdf->Get<double>("amp_x") : 12.0;
    this->ampY_ = sdf->HasElement("amp_y") ? sdf->Get<double>("amp_y") : 6.5;
    this->freqX_ = sdf->HasElement("freq_x") ? sdf->Get<double>("freq_x") : 0.22;
    this->freqY_ = sdf->HasElement("freq_y") ? sdf->Get<double>("freq_y") : 0.17;
    this->phaseX_ = sdf->HasElement("phase_x") ? sdf->Get<double>("phase_x") : 0.0;
    this->phaseY_ = sdf->HasElement("phase_y") ? sdf->Get<double>("phase_y") : 0.65;

    this->harmonicAmpX_ =
        sdf->HasElement("harmonic_x_amp") ? sdf->Get<double>("harmonic_x_amp") : 3.2;
    this->harmonicAmpY_ =
        sdf->HasElement("harmonic_y_amp") ? sdf->Get<double>("harmonic_y_amp") : 2.4;
    this->harmonicFreqX_ =
        sdf->HasElement("harmonic_x_freq") ? sdf->Get<double>("harmonic_x_freq") : 0.52;
    this->harmonicFreqY_ =
        sdf->HasElement("harmonic_y_freq") ? sdf->Get<double>("harmonic_y_freq") : 0.44;
    this->harmonicPhaseX_ =
        sdf->HasElement("harmonic_x_phase") ? sdf->Get<double>("harmonic_x_phase") : 0.35;
    this->harmonicPhaseY_ =
        sdf->HasElement("harmonic_y_phase") ? sdf->Get<double>("harmonic_y_phase") : -0.25;

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&PlatformMotionPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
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

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double dt = (info.simTime - this->lastUpdateTime_).Double();
    if (dt <= 0.0)
    {
      return;
    }

    this->lastUpdateTime_ = info.simTime;
    this->elapsedTime_ += dt;

    const double t = this->elapsedTime_;
    const double phaseX = this->freqX_ * t + this->phaseX_;
    const double phaseY = this->freqY_ * t + this->phaseY_;
    const double harmonicPhaseX = this->harmonicFreqX_ * t + this->harmonicPhaseX_;
    const double harmonicPhaseY = this->harmonicFreqY_ * t + this->harmonicPhaseY_;

    const double x = this->basePose_.Pos().X() +
                     this->ampX_ * std::sin(phaseX) +
                     this->harmonicAmpX_ * std::sin(harmonicPhaseX);
    const double y = this->basePose_.Pos().Y() +
                     this->ampY_ * std::sin(phaseY) +
                     this->harmonicAmpY_ * std::sin(harmonicPhaseY);

    const double dx = this->ampX_ * this->freqX_ * std::cos(phaseX) +
                      this->harmonicAmpX_ * this->harmonicFreqX_ * std::cos(harmonicPhaseX);
    const double dy = this->ampY_ * this->freqY_ * std::cos(phaseY) +
                      this->harmonicAmpY_ * this->harmonicFreqY_ * std::cos(harmonicPhaseY);

    const double ddx = -this->ampX_ * this->freqX_ * this->freqX_ * std::sin(phaseX) -
                       this->harmonicAmpX_ * this->harmonicFreqX_ * this->harmonicFreqX_ *
                           std::sin(harmonicPhaseX);
    const double ddy = -this->ampY_ * this->freqY_ * this->freqY_ * std::sin(phaseY) -
                       this->harmonicAmpY_ * this->harmonicFreqY_ * this->harmonicFreqY_ *
                           std::sin(harmonicPhaseY);

    double yaw = this->lastYaw_;
    const double speedSquared = dx * dx + dy * dy;
    if (speedSquared > 1e-6)
    {
      yaw = std::atan2(dy, dx);
      this->lastYaw_ = yaw;
    }
    const double yawRate = speedSquared > 1e-6 ? (dx * ddy - dy * ddx) / speedSquared : 0.0;

    ignition::math::Pose3d pose(
        ignition::math::Vector3d(x, y, this->basePose_.Pos().Z()),
        ignition::math::Quaterniond(0.0, 0.0, WrapAngle(yaw)));

    this->model_->SetLinearVel(ignition::math::Vector3d(dx, dy, 0.0));
    this->model_->SetAngularVel(ignition::math::Vector3d(0.0, 0.0, yawRate));
    this->model_->SetWorldPose(pose);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;

  ignition::math::Pose3d basePose_;
  common::Time lastUpdateTime_;

  double ampX_{12.0};
  double ampY_{6.5};
  double freqX_{0.22};
  double freqY_{0.17};
  double phaseX_{0.0};
  double phaseY_{0.65};
  double harmonicAmpX_{3.2};
  double harmonicAmpY_{2.4};
  double harmonicFreqX_{0.52};
  double harmonicFreqY_{0.44};
  double harmonicPhaseX_{0.35};
  double harmonicPhaseY_{-0.25};

  double elapsedTime_{0.0};
  double lastYaw_{0.0};
};

GZ_REGISTER_MODEL_PLUGIN(PlatformMotionPlugin)
}  // namespace gazebo
