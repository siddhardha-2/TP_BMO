#ifndef TPBMO_GZ_PLUGINS__LIGHT_INTENSITY_PLUGIN_HPP_
#define TPBMO_GZ_PLUGINS__LIGHT_INTENSITY_PLUGIN_HPP_

#include <chrono>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace tpbmo_gz_plugins
{

struct LightSourceSpec
{
  std::string name;
  gz::math::Vector3d position{0.0, 0.0, 0.5};
  double intensity{1.0};
  double scale_a{0.5};
  std::string model{"lorentzian"};  // "lorentzian" | "gaussian" | "inverse_square_3d"
  bool use_2d_distance{true};
};

class LightIntensityPlugin
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:
  LightIntensityPlugin() = default;
  ~LightIntensityPlugin() override = default;

  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm,
    gz::sim::EventManager & event_mgr) override;

  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & ecm) override;

private:
  double EvaluateIntensity(const gz::math::Vector3d & sensor_pos) const;

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Entity sensor_link_{gz::sim::kNullEntity};
  std::string sensor_link_name_{"light_sensor_link"};
  gz::math::Vector3d sensor_offset_{0.0, 0.0, 0.0};

  std::string topic_;
  std::string pose_topic_;
  double update_rate_{20.0};
  std::chrono::steady_clock::duration update_period_{std::chrono::milliseconds(50)};
  std::chrono::steady_clock::duration last_pub_time_{std::chrono::steady_clock::duration::zero()};
  bool first_pub_{true};

  std::string combine_mode_{"sum"};  // "sum" | "max"
  double noise_stddev_{0.0};
  double ambient_{0.0};
  double max_reading_{0.0};  // 0.0 means unclamped
  bool use_world_lights_{false};

  std::vector<LightSourceSpec> sources_;

  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_;
  gz::transport::Node::Publisher pose_pub_;

  mutable std::mt19937 rng_{42};
  mutable std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace tpbmo_gz_plugins

#endif  // TPBMO_GZ_PLUGINS__LIGHT_INTENSITY_PLUGIN_HPP_
