#include <cmath>
#include <functional>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class TruckMotionPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->basePose_ = this->model_->WorldPose();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&TruckMotionPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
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
    const double x = this->basePose_.Pos().X() +
                     10.5 * std::sin(0.08 * t) +
                     2.8 * std::sin(0.20 * t + 0.45);
    const double y = this->basePose_.Pos().Y() +
                     6.0 * std::sin(0.06 * t + 0.70) +
                     1.6 * std::sin(0.18 * t);
    const double dx = 10.5 * 0.08 * std::cos(0.08 * t) +
                      2.8 * 0.20 * std::cos(0.20 * t + 0.45);
    const double dy = 6.0 * 0.06 * std::cos(0.06 * t + 0.70) +
                      1.6 * 0.18 * std::cos(0.18 * t);
    const double ddx = -10.5 * 0.08 * 0.08 * std::sin(0.08 * t) -
                       2.8 * 0.20 * 0.20 * std::sin(0.20 * t + 0.45);
    const double ddy = -6.0 * 0.06 * 0.06 * std::sin(0.06 * t + 0.70) -
                       1.6 * 0.18 * 0.18 * std::sin(0.18 * t);

    const double yaw = std::atan2(dy, dx);
    const double speedSquared = dx * dx + dy * dy;
    const double yawRate = speedSquared > 1e-6 ? (dx * ddy - dy * ddx) / speedSquared : 0.0;

    ignition::math::Pose3d pose(
        ignition::math::Vector3d(x, y, this->basePose_.Pos().Z()),
        ignition::math::Quaterniond(0.0, 0.0, yaw));

    this->model_->SetLinearVel(ignition::math::Vector3d(dx, dy, 0.0));
    this->model_->SetAngularVel(ignition::math::Vector3d(0.0, 0.0, yawRate));
    this->model_->SetWorldPose(pose);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;

  ignition::math::Pose3d basePose_;
  common::Time lastUpdateTime_;
  double elapsedTime_{0.0};
};

GZ_REGISTER_MODEL_PLUGIN(TruckMotionPlugin)
}  // namespace gazebo
