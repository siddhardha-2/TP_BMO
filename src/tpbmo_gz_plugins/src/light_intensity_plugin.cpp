#include "tpbmo_gz_plugins/light_intensity_plugin.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

namespace tpbmo_gz_plugins
{

void LightIntensityPlugin::Configure(
  const gz::sim::Entity & entity,
  const std::shared_ptr<const sdf::Element> & sdf,
  gz::sim::EntityComponentManager & ecm,
  gz::sim::EventManager & /*event_mgr*/)
{
  this->model_ = gz::sim::Model(entity);
  if (!this->model_.Valid(ecm))
  {
    gzerr << "[LightIntensityPlugin] Plugin must be attached to a valid model.\n";
    return;
  }

  const std::string model_name = this->model_.Name(ecm);

  if (sdf->HasElement("sensor_link"))
  {
    this->sensor_link_name_ = sdf->Get<std::string>("sensor_link");
  }
  this->sensor_link_ = this->model_.LinkByName(ecm, this->sensor_link_name_);
  if (this->sensor_link_ == gz::sim::kNullEntity)
  {
    gzwarn << "[LightIntensityPlugin] Link '" << this->sensor_link_name_
           << "' not found in model '" << model_name
           << "'. Falling back to canonical link.\n";
    this->sensor_link_ = this->model_.CanonicalLink(ecm);
  }

  if (sdf->HasElement("sensor_offset"))
  {
    this->sensor_offset_ = sdf->Get<gz::math::Vector3d>("sensor_offset");
  }

  if (sdf->HasElement("topic"))
  {
    this->topic_ = sdf->Get<std::string>("topic");
  }
  else
  {
    this->topic_ = "/model/" + model_name + "/light_intensity";
  }

  if (sdf->HasElement("pose_topic"))
  {
    this->pose_topic_ = sdf->Get<std::string>("pose_topic");
  }
  else
  {
    this->pose_topic_ = "/model/" + model_name + "/world_odom";
  }

  if (sdf->HasElement("update_rate"))
  {
    this->update_rate_ = std::max(0.1, sdf->Get<double>("update_rate"));
  }
  const auto period_ns = static_cast<int64_t>(1e9 / this->update_rate_);
  this->update_period_ = std::chrono::nanoseconds(period_ns);

  if (sdf->HasElement("combine_mode"))
  {
    this->combine_mode_ = sdf->Get<std::string>("combine_mode");
  }
  if (sdf->HasElement("noise_stddev"))
  {
    this->noise_stddev_ = std::max(0.0, sdf->Get<double>("noise_stddev"));
  }
  if (sdf->HasElement("noise_seed"))
  {
    this->rng_.seed(static_cast<unsigned int>(sdf->Get<int>("noise_seed")));
  }
  if (sdf->HasElement("ambient"))
  {
    this->ambient_ = sdf->Get<double>("ambient");
  }
  if (sdf->HasElement("max_reading"))
  {
    this->max_reading_ = std::max(0.0, sdf->Get<double>("max_reading"));
  }
  if (sdf->HasElement("use_world_lights"))
  {
    this->use_world_lights_ = sdf->Get<bool>("use_world_lights");
  }

  // Parse explicit <light_source> specifications from SDF
  auto elem = sdf->FindElement("light_source");
  while (elem)
  {
    LightSourceSpec src;
    if (elem->HasElement("name"))
      src.name = elem->Get<std::string>("name");
    double x = elem->HasElement("x") ? elem->Get<double>("x") : 0.0;
    double y = elem->HasElement("y") ? elem->Get<double>("y") : 0.0;
    double z = elem->HasElement("z") ? elem->Get<double>("z") : 0.5;
    src.position.Set(x, y, z);
    if (elem->HasElement("intensity"))
      src.intensity = elem->Get<double>("intensity");
    if (elem->HasElement("scale_a"))
      src.scale_a = std::max(1e-6, elem->Get<double>("scale_a"));
    if (elem->HasElement("model"))
      src.model = elem->Get<std::string>("model");
    if (elem->HasElement("use_2d_distance"))
      src.use_2d_distance = elem->Get<bool>("use_2d_distance");
    this->sources_.push_back(src);
    elem = elem->GetNextElement("light_source");
  }

  // Optionally discover Gazebo <light type="point"> entities from the world
  if (this->sources_.empty() && this->use_world_lights_)
  {
    ecm.Each<gz::sim::components::Light, gz::sim::components::Pose>(
      [this, &ecm](
        const gz::sim::Entity & light_entity,
        const gz::sim::components::Light * light_comp,
        const gz::sim::components::Pose * pose_comp) -> bool
      {
        const auto & l = light_comp->Data();
        if (l.Type() == sdf::LightType::POINT)
        {
          LightSourceSpec src;
          auto * name_comp = ecm.Component<gz::sim::components::Name>(light_entity);
          src.name = name_comp ? name_comp->Data() : "world_point_light";
          src.position = pose_comp->Data().Pos();
          src.intensity = l.Intensity();
          src.scale_a = 0.5;
          src.model = "lorentzian";
          src.use_2d_distance = true;
          this->sources_.push_back(src);
        }
        return true;
      });
  }

  this->pub_ = this->node_.Advertise<gz::msgs::Double>(this->topic_);
  this->pose_pub_ = this->node_.Advertise<gz::msgs::Odometry>(this->pose_topic_);
  gzmsg << "[LightIntensityPlugin] Configured for model '" << model_name
        << "' link '" << this->sensor_link_name_
        << "' topic '" << this->topic_
        << "' pose_topic '" << this->pose_topic_
        << "' with " << this->sources_.size()
        << " light source(s) at " << this->update_rate_ << " Hz.\n";
}

double LightIntensityPlugin::EvaluateIntensity(
  const gz::math::Vector3d & sensor_pos) const
{
  double total = 0.0;
  for (const auto & src : this->sources_)
  {
    const double dx = sensor_pos.X() - src.position.X();
    const double dy = sensor_pos.Y() - src.position.Y();
    const double dz = src.use_2d_distance ? 0.0 : (sensor_pos.Z() - src.position.Z());
    const double d2 = dx * dx + dy * dy + dz * dz;
    const double a2 = src.scale_a * src.scale_a;

    double val = 0.0;
    if (src.model == "gaussian")
    {
      val = src.intensity * std::exp(-d2 / (2.0 * a2));
    }
    else if (src.model == "inverse_square_3d")
    {
      const double dz3 = sensor_pos.Z() - src.position.Z();
      const double d2_3d = dx * dx + dy * dy + dz3 * dz3;
      val = src.intensity * a2 / (d2_3d + a2);
    }
    else
    {
      // Default Lorentzian / inverse-square falloff matching TP-BMO reference:
      // I(x) = I_0 / (1 + ||x - s||^2 / a^2)
      val = src.intensity / (1.0 + d2 / a2);
    }

    if (this->combine_mode_ == "max")
    {
      total = std::max(total, val);
    }
    else
    {
      total += val;
    }
  }

  double reading = this->ambient_ + total;
  if (this->noise_stddev_ > 0.0)
  {
    reading += this->noise_stddev_ * this->normal_(this->rng_);
  }
  reading = std::max(0.0, reading);
  if (this->max_reading_ > 0.0)
  {
    reading = std::min(this->max_reading_, reading);
  }
  return reading;
}

void LightIntensityPlugin::PostUpdate(
  const gz::sim::UpdateInfo & info,
  const gz::sim::EntityComponentManager & ecm)
{
  if (info.paused || this->sensor_link_ == gz::sim::kNullEntity)
  {
    return;
  }

  if (!this->first_pub_ && (info.simTime - this->last_pub_time_) < this->update_period_)
  {
    return;
  }
  this->first_pub_ = false;
  this->last_pub_time_ = info.simTime;

  const gz::math::Pose3d link_pose = gz::sim::worldPose(this->sensor_link_, ecm);
  const gz::math::Vector3d sensor_pos =
    link_pose.Pos() + link_pose.Rot().RotateVector(this->sensor_offset_);

  const auto sec = std::chrono::duration_cast<std::chrono::seconds>(info.simTime).count();
  const auto nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count() % 1000000000;

  gz::msgs::Double msg;
  msg.mutable_header()->mutable_stamp()->set_sec(sec);
  msg.mutable_header()->mutable_stamp()->set_nsec(nsec);
  msg.set_data(this->EvaluateIntensity(sensor_pos));
  this->pub_.Publish(msg);

  // Also publish true world-frame sensor pose (zero wheel-slip drift, matching mocap setup)
  gz::msgs::Odometry odom_msg;
  odom_msg.mutable_header()->mutable_stamp()->set_sec(sec);
  odom_msg.mutable_header()->mutable_stamp()->set_nsec(nsec);
  odom_msg.mutable_header()->add_data()->set_key("frame_id");
  odom_msg.mutable_header()->mutable_data(0)->add_value("world");
  odom_msg.mutable_header()->add_data()->set_key("child_frame_id");
  odom_msg.mutable_header()->mutable_data(1)->add_value(this->model_.Name(ecm) + "/light_sensor_link");
  odom_msg.mutable_pose()->mutable_position()->set_x(sensor_pos.X());
  odom_msg.mutable_pose()->mutable_position()->set_y(sensor_pos.Y());
  odom_msg.mutable_pose()->mutable_position()->set_z(sensor_pos.Z());
  odom_msg.mutable_pose()->mutable_orientation()->set_x(link_pose.Rot().X());
  odom_msg.mutable_pose()->mutable_orientation()->set_y(link_pose.Rot().Y());
  odom_msg.mutable_pose()->mutable_orientation()->set_z(link_pose.Rot().Z());
  odom_msg.mutable_pose()->mutable_orientation()->set_w(link_pose.Rot().W());
  this->pose_pub_.Publish(odom_msg);
}

}  // namespace tpbmo_gz_plugins

GZ_ADD_PLUGIN(
  tpbmo_gz_plugins::LightIntensityPlugin,
  gz::sim::System,
  tpbmo_gz_plugins::LightIntensityPlugin::ISystemConfigure,
  tpbmo_gz_plugins::LightIntensityPlugin::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
  tpbmo_gz_plugins::LightIntensityPlugin,
  "tpbmo_gz_plugins::LightIntensityPlugin")
