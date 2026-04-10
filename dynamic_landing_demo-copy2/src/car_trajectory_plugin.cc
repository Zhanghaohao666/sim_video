#include <algorithm>
#include <functional>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class CarTrajectoryPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->basePose_ = this->model_->WorldPose();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->speed_ = sdf->HasElement("speed") ? sdf->Get<double>("speed") : 2.0;
    this->minX_ = sdf->HasElement("min_x") ? sdf->Get<double>("min_x") : -8.0;
    this->maxX_ = sdf->HasElement("max_x") ? sdf->Get<double>("max_x") : 8.0;
    this->laneY_ = sdf->HasElement("lane_y") ? sdf->Get<double>("lane_y") : this->basePose_.Pos().Y();

    if (this->minX_ > this->maxX_)
    {
      std::swap(this->minX_, this->maxX_);
    }

    this->currentX_ = std::clamp(this->basePose_.Pos().X(), this->minX_, this->maxX_);

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&CarTrajectoryPlugin::OnUpdate, this, std::placeholders::_1));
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

    this->currentX_ += this->direction_ * this->speed_ * dt;

    if (this->currentX_ >= this->maxX_)
    {
      this->currentX_ = this->maxX_;
      this->direction_ = -1.0;
    }
    else if (this->currentX_ <= this->minX_)
    {
      this->currentX_ = this->minX_;
      this->direction_ = 1.0;
    }

    const double yaw = this->direction_ > 0.0 ? 0.0 : 3.14159265358979323846;
    ignition::math::Pose3d pose(
        ignition::math::Vector3d(this->currentX_, this->laneY_, this->basePose_.Pos().Z()),
        ignition::math::Quaterniond(0.0, 0.0, yaw));

    this->model_->SetLinearVel(ignition::math::Vector3d(this->direction_ * this->speed_, 0.0, 0.0));
    this->model_->SetAngularVel(ignition::math::Vector3d::Zero);
    this->model_->SetWorldPose(pose);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  event::ConnectionPtr updateConnection_;

  ignition::math::Pose3d basePose_;
  common::Time lastUpdateTime_;

  double speed_{2.0};
  double minX_{-8.0};
  double maxX_{8.0};
  double laneY_{0.0};
  double currentX_{0.0};
  double direction_{1.0};
};

GZ_REGISTER_MODEL_PLUGIN(CarTrajectoryPlugin)
}  // namespace gazebo
