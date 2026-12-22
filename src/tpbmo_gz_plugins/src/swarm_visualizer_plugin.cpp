#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cctype>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/marker_v.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace tpbmo_gz_plugins
{

namespace
{
struct ColorRGBA
{
  float r, g, b, a;
};

struct BotVizState
{
  int id{0};
  std::string name{"tb_0"};
  double x{0.0};
  double y{0.0};
  double r_target{1.5};
  double r_disp{1.5};
  double r_prev_target{1.5};
  std::string mode{"search"};
  int mate{-1};
  double mx{0.0};
  double my{0.0};
  bool is_src{false};
  int stable{0};
  int K{5};
  int turned{0};
  int retire_after{3};
  double sig{0.0};
  double Rc{1.5};
  double pulse_timer{0.0};  // >0 when radius recently grew (+) or shrank (-)
  int pulse_dir{0};         // +1 grew, -1 shrank
};

ColorRGBA ModeColor(const std::string & mode, bool is_src)
{
  if (mode == "search") return {0.72f, 0.78f, 0.88f, 0.90f};
  if (mode == "follow") return {0.18f, 0.56f, 0.95f, 0.95f};
  if (mode == "perch")  return {0.98f, 0.68f, 0.08f, 0.95f};
  if (mode == "source") return {0.06f, 0.82f, 0.66f, 0.95f};
  if (mode == "leave")  return {0.96f, 0.44f, 0.12f, 0.95f};
  if (mode == "landed")
  {
    if (is_src) return {0.08f, 0.92f, 0.55f, 1.0f};
    return {0.42f, 0.46f, 0.52f, 0.80f};
  }
  return {0.8f, 0.8f, 0.8f, 0.9f};
}

void SetMaterial(gz::msgs::Marker * m, const ColorRGBA & c, bool emissive = true)
{
  auto * mat = m->mutable_material();
  auto * amb = mat->mutable_ambient();
  auto * diff = mat->mutable_diffuse();
  amb->set_r(c.r); amb->set_g(c.g); amb->set_b(c.b); amb->set_a(c.a);
  diff->set_r(c.r); diff->set_g(c.g); diff->set_b(c.b); diff->set_a(c.a);
  if (emissive)
  {
    auto * em = mat->mutable_emissive();
    em->set_r(c.r * 0.75f); em->set_g(c.g * 0.75f); em->set_b(c.b * 0.75f); em->set_a(c.a);
  }
}

void AddPoint(gz::msgs::Marker * m, double x, double y, double z)
{
  auto * p = m->add_point();
  p->set_x(x);
  p->set_y(y);
  p->set_z(z);
}

// Compact vector stroke font (segments in [0,1]x[0,1]) for Ogre2-compatible 3D floating text.
// Format: {x0, y0, x1, y1}
std::vector<std::array<float, 4>> GlyphSegments(char ch)
{
  switch (std::toupper(static_cast<unsigned char>(ch)))
  {
    case 'A': return {{0,0,0.5f,1},{0.5f,1,1,0},{0.2f,0.42f,0.8f,0.42f}};
    case 'B': return {{0,0,0,1},{0,1,0.8f,1},{0.8f,1,0.95f,0.75f},{0.95f,0.75f,0.8f,0.52f},{0,0.52f,0.8f,0.52f},{0.8f,0.52f,1,0.26f},{1,0.26f,0.8f,0},{0.8f,0,0,0}};
    case 'C': return {{1,0.88f,0.75f,1},{0.75f,1,0.25f,1},{0.25f,1,0,0.75f},{0,0.75f,0,0.25f},{0,0.25f,0.25f,0},{0.25f,0,0.75f,0},{0.75f,0,1,0.12f}};
    case 'D': return {{0,0,0,1},{0,1,0.65f,1},{0.65f,1,1,0.7f},{1,0.7f,1,0.3f},{1,0.3f,0.65f,0},{0.65f,0,0,0}};
    case 'E': return {{1,1,0,1},{0,1,0,0},{0,0,1,0},{0,0.5f,0.75f,0.5f}};
    case 'F': return {{1,1,0,1},{0,1,0,0},{0,0.52f,0.75f,0.52f}};
    case 'G': return {{1,0.88f,0.75f,1},{0.75f,1,0.2f,1},{0.2f,1,0,0.75f},{0,0.75f,0,0.25f},{0,0.25f,0.25f,0},{0.25f,0,0.8f,0},{0.8f,0,1,0.25f},{1,0.25f,1,0.48f},{1,0.48f,0.55f,0.48f}};
    case 'H': return {{0,0,0,1},{1,0,1,1},{0,0.5f,1,0.5f}};
    case 'I': return {{0.2f,1,0.8f,1},{0.5f,1,0.5f,0},{0.2f,0,0.8f,0}};
    case 'J': return {{0.2f,1,0.9f,1},{0.7f,1,0.7f,0.2f},{0.7f,0.2f,0.45f,0},{0.45f,0,0.15f,0},{0.15f,0,0,0.25f}};
    case 'K': return {{0,0,0,1},{1,1,0,0.48f},{0.2f,0.6f,1,0}};
    case 'L': return {{0,1,0,0},{0,0,0.95f,0}};
    case 'M': return {{0,0,0,1},{0,1,0.5f,0.35f},{0.5f,0.35f,1,1},{1,1,1,0}};
    case 'N': return {{0,0,0,1},{0,1,1,0},{1,0,1,1}};
    case 'O': return {{0.2f,1,0.8f,1},{0.8f,1,1,0.75f},{1,0.75f,1,0.25f},{1,0.25f,0.8f,0},{0.8f,0,0.2f,0},{0.2f,0,0,0.25f},{0,0.25f,0,0.75f},{0,0.75f,0.2f,1}};
    case 'P': return {{0,0,0,1},{0,1,0.8f,1},{0.8f,1,1,0.8f},{1,0.8f,1,0.6f},{1,0.6f,0.8f,0.45f},{0.8f,0.45f,0,0.45f}};
    case 'R': return {{0,0,0,1},{0,1,0.8f,1},{0.8f,1,1,0.8f},{1,0.8f,1,0.62f},{1,0.62f,0.8f,0.48f},{0.8f,0.48f,0,0.48f},{0.45f,0.48f,1,0}};
    case 'S': return {{0.95f,0.85f,0.75f,1},{0.75f,1,0.25f,1},{0.25f,1,0.05f,0.8f},{0.05f,0.8f,0.2f,0.55f},{0.2f,0.55f,0.8f,0.45f},{0.8f,0.45f,0.95f,0.2f},{0.95f,0.2f,0.75f,0},{0.75f,0,0.25f,0},{0.25f,0,0.05f,0.15f}};
    case 'T': return {{0,1,1,1},{0.5f,1,0.5f,0}};
    case 'U': return {{0,1,0,0.22f},{0,0.22f,0.25f,0},{0.25f,0,0.75f,0},{0.75f,0,1,0.22f},{1,0.22f,1,1}};
    case 'V': return {{0,1,0.5f,0},{0.5f,0,1,1}};
    case 'W': return {{0,1,0.22f,0},{0.22f,0,0.5f,0.55f},{0.5f,0.55f,0.78f,0},{0.78f,0,1,1}};
    case 'X': return {{0,0,1,1},{0,1,1,0}};
    case 'Y': return {{0,1,0.5f,0.5f},{1,1,0.5f,0.5f},{0.5f,0.5f,0.5f,0}};
    case 'Z': return {{0,1,1,1},{1,1,0,0},{0,0,1,0}};
    case '0': return {{0.2f,1,0.8f,1},{0.8f,1,1,0.78f},{1,0.78f,1,0.22f},{1,0.22f,0.8f,0},{0.8f,0,0.2f,0},{0.2f,0,0,0.22f},{0,0.22f,0,0.78f},{0,0.78f,0.2f,1},{0.15f,0.15f,0.85f,0.85f}};
    case '1': return {{0.25f,0.78f,0.55f,1},{0.55f,1,0.55f,0},{0.2f,0,0.85f,0}};
    case '2': return {{0.05f,0.8f,0.28f,1},{0.28f,1,0.78f,1},{0.78f,1,0.95f,0.78f},{0.95f,0.78f,0.05f,0},{0.05f,0,0.95f,0}};
    case '3': return {{0.05f,0.85f,0.3f,1},{0.3f,1,0.8f,1},{0.8f,1,0.95f,0.75f},{0.95f,0.75f,0.7f,0.52f},{0.4f,0.52f,0.75f,0.52f},{0.75f,0.52f,0.95f,0.28f},{0.95f,0.28f,0.78f,0},{0.78f,0,0.25f,0},{0.25f,0,0.05f,0.16f}};
    case '4': return {{0.75f,0,0.75f,1},{0.75f,1,0.05f,0.34f},{0.05f,0.34f,0.98f,0.34f}};
    case '5': return {{0.92f,1,0.12f,1},{0.12f,1,0.1f,0.55f},{0.1f,0.55f,0.75f,0.55f},{0.75f,0.55f,0.95f,0.32f},{0.95f,0.32f,0.75f,0},{0.75f,0,0.18f,0},{0.18f,0,0.05f,0.15f}};
    case '6': return {{0.88f,0.9f,0.68f,1},{0.68f,1,0.25f,1},{0.25f,1,0.05f,0.72f},{0.05f,0.72f,0.05f,0.25f},{0.05f,0.25f,0.28f,0},{0.28f,0,0.75f,0},{0.75f,0,0.95f,0.25f},{0.95f,0.25f,0.75f,0.5f},{0.75f,0.5f,0.05f,0.5f}};
    case '7': return {{0.05f,1,0.95f,1},{0.95f,1,0.35f,0}};
    case '8': return {{0.22f,0.52f,0.78f,0.52f},{0.22f,1,0.78f,1},{0.22f,0,0.78f,0},{0.22f,1,0.05f,0.78f},{0.05f,0.78f,0.22f,0.52f},{0.78f,1,0.95f,0.78f},{0.95f,0.78f,0.78f,0.52f},{0.22f,0.52f,0.05f,0.24f},{0.05f,0.24f,0.22f,0},{0.78f,0.52f,0.95f,0.24f},{0.95f,0.24f,0.78f,0}};
    case '9': return {{0.12f,0.1f,0.32f,0},{0.32f,0,0.75f,0},{0.75f,0,0.95f,0.28f},{0.95f,0.28f,0.95f,0.78f},{0.95f,0.78f,0.75f,1},{0.75f,1,0.25f,1},{0.25f,1,0.05f,0.75f},{0.05f,0.75f,0.25f,0.5f},{0.25f,0.5f,0.95f,0.5f}};
    case '=': return {{0.12f,0.62f,0.88f,0.62f},{0.12f,0.35f,0.88f,0.35f}};
    case '-': return {{0.15f,0.5f,0.85f,0.5f}};
    case '+': return {{0.5f,0.18f,0.5f,0.82f},{0.15f,0.5f,0.85f,0.5f}};
    case '.': return {{0.45f,0.0f,0.55f,0.0f},{0.45f,0.08f,0.55f,0.08f}};
    case '/': return {{0.15f,0.0f,0.85f,1.0f}};
    case ':': return {{0.48f,0.72f,0.52f,0.72f},{0.48f,0.22f,0.52f,0.22f}};
    case '>': return {{0.15f,0.82f,0.85f,0.5f},{0.85f,0.5f,0.15f,0.18f}};
    case '_': return {{0.05f,0.02f,0.95f,0.02f}};
    default:  return {};
  }
}

void AppendTextLines(
  gz::msgs::Marker * m,
  const std::string & text,
  double cx, double cy, double cz,
  double char_h, double tilt_rad)
{
  const double char_w = char_h * 0.62;
  const double gap = char_h * 0.24;
  const double stride = char_w + gap;
  const double total_w = text.empty() ? 0.0 : (text.size() * stride - gap);
  const double x_start = cx - 0.5 * total_w;
  const double ct = std::cos(tilt_rad);
  const double st = std::sin(tilt_rad);

  for (size_t idx = 0; idx < text.size(); ++idx)
  {
    const auto segs = GlyphSegments(text[idx]);
    const double ox = x_start + idx * stride;
    for (const auto & s : segs)
    {
      const double lx0 = ox + s[0] * char_w;
      const double ly0 = s[1] * char_h;
      const double lx1 = ox + s[2] * char_w;
      const double ly1 = s[3] * char_h;
      // Tilt around X axis so label is crisp from both side & overhead Gazebo camera
      AddPoint(m, lx0, cy - ly0 * st, cz + ly0 * ct);
      AddPoint(m, lx1, cy - ly1 * st, cz + ly1 * ct);
    }
  }
}

}  // namespace

class SwarmVisualizerPlugin
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:
  SwarmVisualizerPlugin() = default;
  ~SwarmVisualizerPlugin() override = default;

  void Configure(
    const gz::sim::Entity & /*entity*/,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & /*ecm*/,
    gz::sim::EventManager & /*event_mgr*/) override
  {
    if (sdf->HasElement("viz_topic"))
    {
      this->viz_topic_ = sdf->Get<std::string>("viz_topic");
    }
    if (sdf->HasElement("update_rate"))
    {
      this->update_rate_ = std::max(1.0, sdf->Get<double>("update_rate"));
    }
    this->update_period_ = std::chrono::nanoseconds(static_cast<int64_t>(1e9 / this->update_rate_));

    this->node_.Subscribe(this->viz_topic_, &SwarmVisualizerPlugin::OnVizMsg, this);
    gzmsg << "[SwarmVisualizerPlugin] Subscribed to '" << this->viz_topic_
          << "' at " << this->update_rate_ << " Hz (animating /marker_array).\n";
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & /*ecm*/) override
  {
    if (info.paused) return;
    if (!this->first_ && (info.simTime - this->last_pub_) < this->update_period_)
    {
      return;
    }
    const double dt = this->first_
      ? (1.0 / this->update_rate_)
      : std::clamp(std::chrono::duration<double>(info.simTime - this->last_pub_).count(), 0.01, 0.25);
    this->first_ = false;
    this->last_pub_ = info.simTime;
    this->anim_time_ += dt;

    // Avoid piling up async requests if no GUI MarkerManager is listening
    if (this->inflight_.load())
    {
      return;
    }

    std::vector<BotVizState> snapshot;
    {
      std::lock_guard<std::mutex> lock(this->mutex_);
      if (this->bots_.empty()) return;

      const double smooth = 1.0 - std::exp(-6.5 * dt);  // smooth radius ease
      for (auto & kv : this->bots_)
      {
        auto & b = kv.second;
        b.r_disp += smooth * (b.r_target - b.r_disp);
        if (b.pulse_timer > 0.0)
        {
          b.pulse_timer = std::max(0.0, b.pulse_timer - dt);
        }
        snapshot.push_back(b);
      }
    }

    gz::msgs::Marker_V arr;
    const int n_seg = 48;

    for (const auto & b : snapshot)
    {
      const uint64_t base_id = static_cast<uint64_t>(b.id * 20 + 1);
      ColorRGBA col = ModeColor(b.mode, b.is_src);

      // Radius ring grows/shrinks with pulse highlight
      const bool growing = (b.pulse_timer > 0.0 && b.pulse_dir > 0);
      const bool shrinking = (b.pulse_timer > 0.0 && b.pulse_dir < 0);
      ColorRGBA ring_col = col;
      double ring_w = 0.032;
      if (growing)
      {
        ring_col = {0.10f, 0.96f, 0.45f, 0.98f};
        ring_w = 0.058;
      }
      else if (shrinking)
      {
        ring_col = {0.98f, 0.22f, 0.48f, 0.98f};
        ring_w = 0.058;
      }
      else if (b.mode == "source" || (b.mode == "landed" && b.is_src))
      {
        ring_w = 0.046;
      }

      // 1. Bold animated territory / sensing ring (TRIANGLE_STRIP annulus on floor)
      const double rad = (b.mode == "source" || (b.mode == "landed" && b.is_src))
        ? b.Rc
        : std::max(0.05, b.r_disp);
      const bool show_ring = !(b.mode == "landed" && !b.is_src);

      auto * ring = arr.add_marker();
      ring->set_ns("tpbmo");
      ring->set_id(base_id + 0);
      ring->set_visibility(gz::msgs::Marker::GUI);
      if (show_ring)
      {
        ring->set_action(gz::msgs::Marker::ADD_MODIFY);
        ring->set_type(gz::msgs::Marker::TRIANGLE_STRIP);
        ring->mutable_scale()->set_x(1.0);
        ring->mutable_scale()->set_y(1.0);
        ring->mutable_scale()->set_z(1.0);
        SetMaterial(ring, ring_col, true);
        const double r_in = std::max(0.02, rad - ring_w * 0.5);
        const double r_out = rad + ring_w * 0.5;
        const double z_ring = 0.012 + 0.002 * b.id;
        for (int k = 0; k <= n_seg; ++k)
        {
          const double th = (2.0 * M_PI * k) / n_seg;
          const double ct = std::cos(th);
          const double st = std::sin(th);
          AddPoint(ring, b.x + r_in * ct, b.y + r_in * st, z_ring);
          AddPoint(ring, b.x + r_out * ct, b.y + r_out * st, z_ring);
        }
      }
      else
      {
        ring->set_action(gz::msgs::Marker::DELETE_MARKER);
      }

      // 2. Soft translucent territory fill disc (TRIANGLE_FAN)
      auto * fill = arr.add_marker();
      fill->set_ns("tpbmo");
      fill->set_id(base_id + 1);
      fill->set_visibility(gz::msgs::Marker::GUI);
      if (show_ring && b.mode != "leave")
      {
        fill->set_action(gz::msgs::Marker::ADD_MODIFY);
        fill->set_type(gz::msgs::Marker::TRIANGLE_FAN);
        fill->mutable_scale()->set_x(1.0);
        fill->mutable_scale()->set_y(1.0);
        fill->mutable_scale()->set_z(1.0);
        ColorRGBA fcol = ring_col;
        fcol.a = (growing || shrinking) ? 0.16f : 0.08f;
        SetMaterial(fill, fcol, false);
        const double z_fill = 0.006 + 0.0008 * b.id;
        AddPoint(fill, b.x, b.y, z_fill);
        for (int k = 0; k <= n_seg; ++k)
        {
          const double th = (2.0 * M_PI * k) / n_seg;
          AddPoint(fill, b.x + rad * std::cos(th), b.y + rad * std::sin(th), z_fill);
        }
      }
      else
      {
        fill->set_action(gz::msgs::Marker::DELETE_MARKER);
      }

      // 3. Dashed outer shadow zone ring (2*R_c) for confirmed SOURCE / LANDED source
      auto * shadow = arr.add_marker();
      shadow->set_ns("tpbmo");
      shadow->set_id(base_id + 2);
      shadow->set_visibility(gz::msgs::Marker::GUI);
      if (b.is_src && (b.mode == "source" || b.mode == "landed"))
      {
        shadow->set_action(gz::msgs::Marker::ADD_MODIFY);
        shadow->set_type(gz::msgs::Marker::LINE_LIST);
        shadow->mutable_scale()->set_x(1.0);
        shadow->mutable_scale()->set_y(1.0);
        shadow->mutable_scale()->set_z(1.0);
        SetMaterial(shadow, {0.06f, 0.72f, 0.58f, 0.65f}, true);
        const double rs = 2.0 * b.Rc;
        const int dashes = 32;
        for (int k = 0; k < dashes; ++k)
        {
          const double a0 = (2.0 * M_PI * k) / dashes;
          const double a1 = a0 + (2.0 * M_PI * 0.55) / dashes;
          AddPoint(shadow, b.x + rs * std::cos(a0), b.y + rs * std::sin(a0), 0.014);
          AddPoint(shadow, b.x + rs * std::cos(a1), b.y + rs * std::sin(a1), 0.014);
        }
      }
      else
      {
        shadow->set_action(gz::msgs::Marker::DELETE_MARKER);
      }

      // 4. Directional l-mate arrow for FOLLOW robots
      auto * arrow = arr.add_marker();
      arrow->set_ns("tpbmo");
      arrow->set_id(base_id + 3);
      arrow->set_visibility(gz::msgs::Marker::GUI);
      if (b.mode == "follow" && b.mate >= 0)
      {
        const double dx = b.mx - b.x;
        const double dy = b.my - b.y;
        const double d = std::hypot(dx, dy);
        if (d > 0.08)
        {
          arrow->set_action(gz::msgs::Marker::ADD_MODIFY);
          arrow->set_type(gz::msgs::Marker::LINE_LIST);
          arrow->mutable_scale()->set_x(1.0);
          arrow->mutable_scale()->set_y(1.0);
          arrow->mutable_scale()->set_z(1.0);
          SetMaterial(arrow, {0.10f, 0.55f, 1.0f, 1.0f}, true);
          const double ux = dx / d;
          const double uy = dy / d;
          const double z_a = 0.22;
          const double ex = b.mx - 0.14 * ux;
          const double ey = b.my - 0.14 * uy;
          AddPoint(arrow, b.x + 0.10 * ux, b.y + 0.10 * uy, z_a);
          AddPoint(arrow, ex, ey, z_a);
          // Arrowhead V wings
          const double head = 0.10;
          const double px = -uy;
          const double py = ux;
          AddPoint(arrow, ex, ey, z_a);
          AddPoint(arrow, ex - head * ux + 0.055 * px, ey - head * uy + 0.055 * py, z_a);
          AddPoint(arrow, ex, ey, z_a);
          AddPoint(arrow, ex - head * ux - 0.055 * px, ey - head * uy - 0.055 * py, z_a);
        }
        else
        {
          arrow->set_action(gz::msgs::Marker::DELETE_MARKER);
        }
      }
      else
      {
        arrow->set_action(gz::msgs::Marker::DELETE_MARKER);
      }

      // 5. Floating color-coded 3D role orb / beacon above robot
      auto * orb = arr.add_marker();
      orb->set_ns("tpbmo");
      orb->set_id(base_id + 4);
      orb->set_visibility(gz::msgs::Marker::GUI);
      orb->set_action(gz::msgs::Marker::ADD_MODIFY);
      const double bob = (b.mode == "landed") ? 0.0 : (0.025 * std::sin(3.5 * this->anim_time_ + b.id));
      orb->mutable_pose()->mutable_position()->set_x(b.x);
      orb->mutable_pose()->mutable_position()->set_y(b.y);
      orb->mutable_pose()->mutable_position()->set_z(0.32 + bob);
      if (b.mode == "perch")
      {
        orb->set_type(gz::msgs::Marker::CYLINDER);
        orb->mutable_scale()->set_x(0.11);
        orb->mutable_scale()->set_y(0.11);
        orb->mutable_scale()->set_z(0.05);
      }
      else if (b.mode == "source" || (b.mode == "landed" && b.is_src))
      {
        orb->set_type(gz::msgs::Marker::BOX);
        orb->mutable_scale()->set_x(0.085);
        orb->mutable_scale()->set_y(0.085);
        orb->mutable_scale()->set_z(0.085);
        orb->mutable_pose()->mutable_orientation()->set_z(std::sin(this->anim_time_ * 1.4));
        orb->mutable_pose()->mutable_orientation()->set_w(std::cos(this->anim_time_ * 1.4));
      }
      else
      {
        orb->set_type(gz::msgs::Marker::SPHERE);
        const double sc = (b.mode == "landed") ? 0.065 : 0.095;
        orb->mutable_scale()->set_x(sc);
        orb->mutable_scale()->set_y(sc);
        orb->mutable_scale()->set_z(sc);
      }
      SetMaterial(orb, col, true);

      // 6. Floating 3D stroke-font phase label above robot (line 1 = robot+role, line 2 = radius/info)
      std::string line1 = b.name;
      for (auto & c : line1) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
      std::string line2;

      char buf[64];
      if (b.mode == "search")
      {
        line1 += " SEARCH";
        std::snprintf(buf, sizeof(buf), "R=%.2fM%s", b.r_disp, growing ? " +" : (shrinking ? " -" : ""));
        line2 = buf;
      }
      else if (b.mode == "follow")
      {
        if (b.mate >= 0)
        {
          std::snprintf(buf, sizeof(buf), " FOLLOW>TB%d", b.mate);
          line1 += buf;
        }
        else
        {
          line1 += " FOLLOW";
        }
        std::snprintf(buf, sizeof(buf), "R=%.2fM%s", b.r_disp, growing ? " +" : (shrinking ? " -" : ""));
        line2 = buf;
      }
      else if (b.mode == "perch")
      {
        std::snprintf(buf, sizeof(buf), " PERCH %d/%d", b.stable, b.K);
        line1 += buf;
        std::snprintf(buf, sizeof(buf), "R=%.2fM%s", b.r_disp, growing ? " +" : (shrinking ? " -" : ""));
        line2 = buf;
      }
      else if (b.mode == "source")
      {
        line1 += " SOURCE";
        std::snprintf(buf, sizeof(buf), "SIG=%.3fM", b.sig);
        line2 = buf;
      }
      else if (b.mode == "leave")
      {
        std::snprintf(buf, sizeof(buf), " LEAVE %d/%d", b.turned, b.retire_after);
        line1 += buf;
        line2 = "OUT OF RC";
      }
      else
      {
        line1 += b.is_src ? " LANDED SRC" : " LANDED";
        line2 = b.is_src ? "PEAK LOCKED" : "RETIRED";
      }

      auto * lbl = arr.add_marker();
      lbl->set_ns("tpbmo");
      lbl->set_id(base_id + 5);
      lbl->set_visibility(gz::msgs::Marker::GUI);
      lbl->set_action(gz::msgs::Marker::ADD_MODIFY);
      lbl->set_type(gz::msgs::Marker::LINE_LIST);
      lbl->mutable_scale()->set_x(1.0);
      lbl->mutable_scale()->set_y(1.0);
      lbl->mutable_scale()->set_z(1.0);
      ColorRGBA tcol = (growing) ? ColorRGBA{0.10f, 0.98f, 0.45f, 1.0f}
                     : (shrinking) ? ColorRGBA{1.0f, 0.30f, 0.52f, 1.0f}
                     : col;
      SetMaterial(lbl, tcol, true);
      // Slight tilt so text reads cleanly from angled overhead Gazebo camera
      AppendTextLines(lbl, line1, b.x, b.y, 0.56 + bob, 0.115, 0.55);
      AppendTextLines(lbl, line2, b.x, b.y + 0.08, 0.43 + bob, 0.085, 0.55);
    }

    this->inflight_.store(true);
    std::function<void(const gz::msgs::Boolean &, bool)> cb =
      [this](const gz::msgs::Boolean & /*rep*/, const bool /*result*/)
      {
        this->inflight_.store(false);
      };
    if (!this->node_.Request("/marker_array", arr, cb))
    {
      this->inflight_.store(false);
    }
  }

private:
  // Payload format: semi-colon separated robot records
  // id|name|x|y|r|mode|mate|is_src|stable|K|turned|retire_after|sig|Rc|mx|my
  void OnVizMsg(const gz::msgs::StringMsg & msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    std::stringstream ss(msg.data());
    std::string rec;
    while (std::getline(ss, rec, ';'))
    {
      if (rec.empty()) continue;
      std::vector<std::string> tok;
      std::stringstream rs(rec);
      std::string item;
      while (std::getline(rs, item, '|'))
      {
        tok.push_back(item);
      }
      if (tok.size() < 16) continue;

      const int id = std::stoi(tok[0]);
      auto it = this->bots_.find(id);
      const bool is_new = (it == this->bots_.end());
      BotVizState & b = this->bots_[id];
      b.id = id;
      b.name = tok[1];
      b.x = std::stod(tok[2]);
      b.y = std::stod(tok[3]);
      const double new_r = std::stod(tok[4]);
      b.mode = tok[5];
      b.mate = std::stoi(tok[6]);
      b.is_src = (std::stoi(tok[7]) != 0);
      b.stable = std::stoi(tok[8]);
      b.K = std::stoi(tok[9]);
      b.turned = std::stoi(tok[10]);
      b.retire_after = std::stoi(tok[11]);
      b.sig = std::stod(tok[12]);
      b.Rc = std::stod(tok[13]);
      b.mx = std::stod(tok[14]);
      b.my = std::stod(tok[15]);

      if (is_new)
      {
        b.r_disp = new_r;
        b.r_target = new_r;
        b.r_prev_target = new_r;
      }
      else
      {
        if (std::abs(new_r - b.r_target) > 0.02)
        {
          b.pulse_dir = (new_r > b.r_target) ? 1 : -1;
          b.pulse_timer = 1.6;  // pulse ring green (+) or magenta (-) for 1.6 sim-sec
          b.r_prev_target = b.r_target;
        }
        b.r_target = new_r;
      }
    }
  }

  std::string viz_topic_{"/tpbmo/viz"};
  double update_rate_{15.0};
  std::chrono::steady_clock::duration update_period_{std::chrono::milliseconds(66)};
  std::chrono::steady_clock::duration last_pub_{std::chrono::steady_clock::duration::zero()};
  bool first_{true};
  double anim_time_{0.0};

  std::mutex mutex_;
  std::unordered_map<int, BotVizState> bots_;
  std::atomic<bool> inflight_{false};
  gz::transport::Node node_;
};

}  // namespace tpbmo_gz_plugins

GZ_ADD_PLUGIN(
  tpbmo_gz_plugins::SwarmVisualizerPlugin,
  gz::sim::System,
  tpbmo_gz_plugins::SwarmVisualizerPlugin::ISystemConfigure,
  tpbmo_gz_plugins::SwarmVisualizerPlugin::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
  tpbmo_gz_plugins::SwarmVisualizerPlugin,
  "tpbmo_gz_plugins::SwarmVisualizerPlugin")
