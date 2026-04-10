#include <cmath>
#include <functional>
#include <string>
#include <utility>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class PayloadBallisticsPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    this->model_ = std::move(model);
    this->world_ = this->model_->GetWorld();
    this->lastUpdateTime_ = this->world_->SimTime();

    this->targetModelName_ =
        sdf->HasElement("target_model") ? sdf->Get<std::string>("target_model") : "target_pad";
    this->dragFactor_ =
        sdf->HasElement("drag_factor") ? sdf->Get<double>("drag_factor") : 0.040;
    this->impactTolerance_ =
        sdf->HasElement("impact_tolerance") ? sdf->Get<double>("impact_tolerance") : 0.015;
    this->angularDamping_ =
        sdf->HasElement("angular_damping") ? sdf->Get<double>("angular_damping") : 0.05;

    this->dragFactor_ = std::max(this->dragFactor_, 0.0);
    this->impactTolerance_ = std::max(this->impactTolerance_, 0.0);
    this->angularDamping_ = std::max(this->angularDamping_, 0.0);

    this->payloadLink_ = this->model_->GetLink("base_link");
    if (!this->payloadLink_ && !this->model_->GetLinks().empty())
    {
      this->payloadLink_ = this->model_->GetLinks().front();
    }

    if (this->payloadLink_ && this->payloadLink_->GetInertial())
    {
      this->mass_ = std::max(this->payloadLink_->GetInertial()->Mass(), 0.05);
    }
    if (this->payloadLink_)
    {
      const auto bbox = this->payloadLink_->CollisionBoundingBox();
      if (bbox.Size().Z() > 1e-3)
      {
        this->payloadHalfHeight_ = 0.5 * bbox.Size().Z();
      }
    }

    this->updateConnection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&PayloadBallisticsPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  bool ResolveTarget()
  {
    if (!this->targetModel_)
    {
      this->targetModel_ = this->world_->ModelByName(this->targetModelName_);
    }
    if (!this->targetModel_)
    {
      return false;
    }
    if (this->targetReady_)
    {
      return true;
    }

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

    this->targetCenter_ = ignition::math::Vector3d(bbox.Center().X(), bbox.Center().Y(), bbox.Max().Z());
    this->targetTopZ_ = bbox.Max().Z();
    this->targetRadius_ = 0.25 * (bbox.Size().X() + bbox.Size().Y());
    this->targetReady_ = this->targetRadius_ > 0.05;
    return this->targetReady_;
  }

  bool IsAttached() const
  {
    if (!this->payloadLink_)
    {
      return false;
    }
    return this->payloadLink_->GetKinematic() || !this->payloadLink_->GetGravityMode();
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double dt = (info.simTime - this->lastUpdateTime_).Double();
    if (dt <= 0.0 || !this->payloadLink_)
    {
      return;
    }
    this->lastUpdateTime_ = info.simTime;

    if (!this->ResolveTarget())
    {
      return;
    }

    const bool attached = this->IsAttached();
    const auto bbox = this->payloadLink_->CollisionBoundingBox();
    const double bottomZ = bbox.Min().Z();
    if (this->payloadHalfHeight_ <= 0.0 && bbox.Size().Z() > 1e-3)
    {
      this->payloadHalfHeight_ = 0.5 * bbox.Size().Z();
    }

    if (attached)
    {
      this->wasAboveImpactPlane_ = true;
      this->wasAttached_ = true;
      return;
    }

    const auto linearVelocity = this->payloadLink_->WorldLinearVel();
    const double speed = linearVelocity.Length();
    if (speed > 1e-6)
    {
      const ignition::math::Vector3d dragForce = -this->mass_ * this->dragFactor_ * speed * linearVelocity;
      this->payloadLink_->AddForce(dragForce);
    }

    if (this->angularDamping_ > 0.0)
    {
      this->payloadLink_->AddTorque(-this->angularDamping_ * this->payloadLink_->WorldAngularVel());
    }

    const auto impactPosition = this->payloadLink_->WorldCoGPose().Pos();
    const bool nowBelowImpactPlane = bottomZ <= this->targetTopZ_ + this->impactTolerance_;
    const bool nearGround =
        impactPosition.Z() <= this->targetTopZ_ + 2.0 * std::max(this->payloadHalfHeight_, 0.09) + this->impactTolerance_;

    if (!this->firstImpactRecorded_ && (nowBelowImpactPlane || nearGround))
    {
      const double radialError = std::hypot(
          impactPosition.X() - this->targetCenter_.X(),
          impactPosition.Y() - this->targetCenter_.Y());
      const bool hit = radialError <= this->targetRadius_;

      gzmsg << "[precision_drop] First impact at (" << impactPosition.X() << ", "
            << impactPosition.Y() << "), radial error=" << radialError
            << " m, target radius=" << this->targetRadius_
            << " m -> " << (hit ? "HIT" : "MISS") << "\n";

      this->firstImpactRecorded_ = true;
    }

    this->wasAboveImpactPlane_ = !nowBelowImpactPlane;
    this->wasAttached_ = false;
  }

  physics::ModelPtr model_;
  physics::ModelPtr targetModel_;
  physics::WorldPtr world_;
  physics::LinkPtr payloadLink_;
  event::ConnectionPtr updateConnection_;

  common::Time lastUpdateTime_;

  std::string targetModelName_;

  ignition::math::Vector3d targetCenter_{0.0, 0.0, 0.0};

  double dragFactor_{0.040};
  double impactTolerance_{0.015};
  double angularDamping_{0.05};
  double mass_{0.35};
  double payloadHalfHeight_{0.09};
  double targetTopZ_{0.0};
  double targetRadius_{1.0};

  bool targetReady_{false};
  bool wasAttached_{true};
  bool wasAboveImpactPlane_{true};
  bool firstImpactRecorded_{false};
};

GZ_REGISTER_MODEL_PLUGIN(PayloadBallisticsPlugin)
}  // namespace gazebo
