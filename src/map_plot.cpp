// SPDX-License-Identifier: Apache-2.0
#include "rviz_bag_navigator/map_plot.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <tf2/exceptions.h>
#include <tf2_msgs/msg/tf_message.hpp>
#if __has_include(<tf2/buffer_core.hpp>)
#include <tf2/buffer_core.hpp>
#else
#include <tf2/buffer_core.h>
#endif

namespace rviz_bag_navigator
{
namespace
{

constexpr int64_t kPoseStepNs = 100000000LL;  // one sample per 0.1 s of bag time
constexpr size_t kMaxSpots = 300;             // hit markers after grouping, all rules
constexpr size_t kMaxPathPoints = 4000;

constexpr const char * kTf = "tf2_msgs/msg/TFMessage";
constexpr const char * kPoseCov = "geometry_msgs/msg/PoseWithCovarianceStamped";
constexpr const char * kPose = "geometry_msgs/msg/PoseStamped";
constexpr const char * kOdom = "nav_msgs/msg/Odometry";

template<typename MsgT>
auto recvTime(const MsgT & m, int) -> decltype(m.recv_timestamp, int64_t())
{
  return static_cast<int64_t>(m.recv_timestamp);
}
template<typename MsgT>
auto recvTime(const MsgT & m, long) -> decltype(m.time_stamp, int64_t())  // NOLINT
{
  return static_cast<int64_t>(m.time_stamp);
}

std::string bare(const std::string & frame)
{
  return !frame.empty() && frame.front() == '/' ? frame.substr(1) : frame;
}

double yawOf(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

template<typename T>
bool deserialize(const rclcpp::SerializedMessage & s, T * out)
{
  static thread_local rclcpp::Serialization<T> ser;
  try {
    ser.deserialize_message(&s, out);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// Adds a sample unless one was taken less than kPoseStepNs ago.
void addSample(std::vector<PoseSample> & v, const PoseSample & p)
{
  if (v.empty() || p.t_ns - v.back().t_ns >= kPoseStepNs) {
    v.push_back(p);
  }
}

std_msgs::msg::ColorRGBA rgba(const PlotColor & c, float a)
{
  std_msgs::msg::ColorRGBA o;
  o.r = c.r;
  o.g = c.g;
  o.b = c.b;
  o.a = a;
  return o;
}

}  // namespace

std::optional<PoseSample> PoseTrack::at(int64_t t_ns, int64_t max_gap_ns) const
{
  if (samples.empty()) {
    return std::nullopt;
  }
  auto it = std::lower_bound(
    samples.begin(), samples.end(), t_ns,
    [](const PoseSample & s, int64_t t) {return s.t_ns < t;});
  const PoseSample * after = it != samples.end() ? &*it : nullptr;
  const PoseSample * before = it != samples.begin() ? &*std::prev(it) : nullptr;
  const bool b_ok = before && t_ns - before->t_ns <= max_gap_ns;
  const bool a_ok = after && after->t_ns - t_ns <= max_gap_ns;
  if (b_ok && a_ok && after->t_ns > before->t_ns) {
    const double f = static_cast<double>(t_ns - before->t_ns) /
      static_cast<double>(after->t_ns - before->t_ns);
    PoseSample p = *before;
    p.t_ns = t_ns;
    p.x += (after->x - before->x) * f;
    p.y += (after->y - before->y) * f;
    p.yaw = f < 0.5 ? before->yaw : after->yaw;
    return p;
  }
  if (b_ok) {
    return *before;
  }
  if (a_ok) {
    return *after;
  }
  return std::nullopt;
}

PoseTrack buildPoseTrack(
  const std::function<std::unique_ptr<rosbag2_cpp::Reader>()> & open_reader,
  const std::map<std::string, std::string> & topic_types,
  const std::string & fixed_frame_in, const std::string & robot_frame_in,
  const std::atomic<bool> & cancel, std::atomic<uint64_t> * done)
{
  PoseTrack track;
  const std::string fixed = bare(fixed_frame_in);
  track.frame = fixed;
  std::vector<std::string> robot_candidates = robot_frame_in.empty() ?
    std::vector<std::string>{"base_footprint", "base_link"} :
    std::vector<std::string>{bare(robot_frame_in)};

  rosbag2_storage::StorageFilter filter;
  for (const auto & [name, type] : topic_types) {
    if (type == kTf || type == kPoseCov || type == kPose || type == kOdom) {
      filter.topics.push_back(name);
    }
  }
  if (filter.topics.empty()) {
    track.error = "the bag has no /tf and no pose topic";
    return track;
  }
  auto reader = open_reader();
  reader->set_filter(filter);

  // TF: a cache of a minute is enough, we only ever ask for the latest transform.
  tf2::BufferCore buffer(tf2::durationFromSec(60.0));
  std::string robot;  // locked once a lookup succeeds
  std::vector<PoseSample> tf_samples;
  int64_t last_try = -1;  // bag time of the last lookup, -1 = none yet
  std::map<std::string, std::vector<PoseSample>> topic_samples;  // fallback, per topic

  while (reader->has_next() && !cancel.load()) {
    auto m = reader->read_next();
    if (done) {
      ++*done;
    }
    const auto type = topic_types.find(m->topic_name);
    if (type == topic_types.end()) {
      continue;
    }
    const int64_t t = recvTime(*m, 0);
    rclcpp::SerializedMessage s(*m->serialized_data);
    if (type->second == kTf) {
      tf2_msgs::msg::TFMessage msg;
      if (!deserialize(s, &msg)) {
        continue;
      }
      const bool is_static = m->topic_name == "/tf_static";
      for (const auto & tr : msg.transforms) {
        try {
          buffer.setTransform(tr, "bag", is_static);
        } catch (const std::exception &) {
        }
      }
      if (last_try >= 0 && t - last_try < kPoseStepNs) {
        continue;
      }
      last_try = t;
      for (const auto & cand : robot.empty() ? robot_candidates : std::vector<std::string>{robot}) {
        try {
          const auto tf = buffer.lookupTransform(fixed, cand, tf2::TimePointZero);
          const auto & q = tf.transform.rotation;
          addSample(
            tf_samples,
            {t, tf.transform.translation.x, tf.transform.translation.y,
              yawOf(q.x, q.y, q.z, q.w)});
          robot = cand;
          break;
        } catch (const tf2::TransformException &) {
        }
      }
      continue;
    }
    // pose topics: only those already in the fixed frame
    std::string frame;
    double x = 0, y = 0, yaw = 0;
    const auto take = [&](const std_msgs::msg::Header & h, const geometry_msgs::msg::Pose & p) {
        frame = bare(h.frame_id);
        x = p.position.x;
        y = p.position.y;
        yaw = yawOf(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
      };
    if (type->second == kPoseCov) {
      geometry_msgs::msg::PoseWithCovarianceStamped msg;
      if (!deserialize(s, &msg)) {continue;}
      take(msg.header, msg.pose.pose);
    } else if (type->second == kPose) {
      geometry_msgs::msg::PoseStamped msg;
      if (!deserialize(s, &msg)) {continue;}
      take(msg.header, msg.pose);
    } else {
      nav_msgs::msg::Odometry msg;
      if (!deserialize(s, &msg)) {continue;}
      take(msg.header, msg.pose.pose);
    }
    if (frame == fixed) {
      addSample(topic_samples[m->topic_name], {t, x, y, yaw});
    }
  }

  if (tf_samples.size() >= 2) {
    track.samples = std::move(tf_samples);
    track.source = "TF " + fixed + " → " + robot;
    return track;
  }
  // No usable TF: the pose topic with the most samples, /amcl_pose first on a tie.
  const std::vector<PoseSample> * best = nullptr;
  std::string best_name;
  for (const auto & [name, v] : topic_samples) {
    if (!best || v.size() > best->size() ||
      (v.size() == best->size() && name == "/amcl_pose"))
    {
      best = &v;
      best_name = name;
    }
  }
  if (best && best->size() >= 1) {
    track.samples = *best;
    track.source = best_name;
    return track;
  }
  track.error = cancel.load() ? "stopped" :
    "no TF from \"" + fixed + "\" to the robot (" +
    (robot_frame_in.empty() ? std::string("base_footprint / base_link") : robot_frame_in) +
    "), and no pose topic in \"" + fixed + "\"";
  return track;
}

visualization_msgs::msg::MarkerArray buildMapMarkers(
  const std::string & frame, const std::vector<PoseSample> & path,
  const std::vector<PlotPoint> & points, const std::vector<PlotColor> & rule_colors,
  const std::vector<PlotSelected> & picked, const std::optional<PlotSelected> & selected,
  PlotStats * stats, double cell_m)
{
  using visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray out;
  {
    Marker clear;
    clear.header.frame_id = frame;
    clear.action = Marker::DELETEALL;
    out.markers.push_back(clear);
  }
  auto base = [&frame](const std::string & ns, int id, int32_t type) {
      Marker m;
      m.header.frame_id = frame;  // stamp 0: latest transform
      m.ns = ns;
      m.id = id;
      m.type = type;
      m.action = Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.frame_locked = false;
      return m;
    };
  PlotStats st;
  st.points = points.size();

  // Robot path, for context: decimated by distance, coarser until it fits.
  if (!path.empty() && (!points.empty() || !picked.empty())) {
    double step = 0.2;
    std::vector<geometry_msgs::msg::Point> pts;
    for (int pass = 0; pass < 8; ++pass, step *= 2.0) {
      pts.clear();
      double lx = 1e300, ly = 1e300;
      for (const auto & s : path) {
        if (std::hypot(s.x - lx, s.y - ly) >= step) {
          geometry_msgs::msg::Point p;
          p.x = s.x;
          p.y = s.y;
          p.z = 0.02;
          pts.push_back(p);
          lx = s.x;
          ly = s.y;
        }
      }
      if (pts.size() <= kMaxPathPoints) {
        break;
      }
    }
    if (pts.size() >= 2) {
      Marker m = base("robot path", 0, Marker::LINE_STRIP);
      m.scale.x = 0.02;  // a faint guide, not a rope
      m.color = rgba({0.55f, 0.55f, 0.55f}, 0.35f);
      m.points = std::move(pts);
      st.path_points = m.points.size();
      out.markers.push_back(std::move(m));
    }
  }

  // Hits, grouped on a grid per rule. Coarsen the grid until few enough spots remain.
  struct Cell
  {
    double sx{0}, sy{0};
    size_t n{0};
  };
  struct Key
  {
    int rule;
    int64_t ix, iy;
    bool operator==(const Key & o) const {return rule == o.rule && ix == o.ix && iy == o.iy;}
  };
  struct KeyHash
  {
    size_t operator()(const Key & k) const
    {
      return std::hash<int64_t>()(k.ix * 73856093LL ^ k.iy * 19349663LL ^ k.rule * 83492791LL);
    }
  };
  std::unordered_map<Key, Cell, KeyHash> cells;
  const double cell = cell_m > 0.0 ? cell_m : groupingCell(points);
  for (const auto & p : points) {
    Key k{p.rule, static_cast<int64_t>(std::floor(p.x / cell)),
      static_cast<int64_t>(std::floor(p.y / cell))};
    auto & c = cells[k];
    c.sx += p.x;
    c.sy += p.y;
    ++c.n;
  }
  st.spots = cells.size();
  st.cell_m = points.empty() ? 0.0 : cell;

  // One SPHERE_LIST per (rule, size class): a handful of markers however many hits.
  // Size grows with the hit count (log scale), so busy places stand out.
  static const size_t kLimits[] = {1, 4, 19, 99, SIZE_MAX};
  static const double kSizes[] = {0.35, 0.5, 0.7, 0.95, 1.25};
  std::map<std::pair<int, int>, Marker> lists;
  struct Spot
  {
    double x, y;
    size_t n;
    int rule;
  };
  std::vector<Spot> spots;
  spots.reserve(cells.size());
  for (const auto & [k, c] : cells) {
    const double x = c.sx / static_cast<double>(c.n);
    const double y = c.sy / static_cast<double>(c.n);
    spots.push_back({x, y, c.n, k.rule});
    int cls = 0;
    while (c.n > kLimits[cls]) {
      ++cls;
    }
    auto & m = lists[{k.rule, cls}];
    if (m.points.empty()) {
      m = base("hits rule " + std::to_string(k.rule + 1), cls, Marker::SPHERE_LIST);
      m.scale.x = m.scale.y = m.scale.z = kSizes[cls];
      const PlotColor col = k.rule >= 0 && k.rule < static_cast<int>(rule_colors.size()) ?
        rule_colors[k.rule] : PlotColor{};
      m.color = rgba(col, 0.85f);
    }
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = 0.15 + 0.03 * k.rule;  // rules side by side do not z-fight
    m.points.push_back(p);
  }
  for (auto & [key, m] : lists) {
    out.markers.push_back(std::move(m));
  }
  // Ticked hits, one by one: a sphere each, an arrow for the heading (arrows are separate
  // markers, so only for the first kMaxArrows; ticking that many by hand is unlikely).
  constexpr size_t kMaxArrows = 200;
  {
    Marker dots = base("ticked hits", 0, Marker::SPHERE_LIST);
    dots.scale.x = dots.scale.y = dots.scale.z = 0.45;
    dots.color = rgba({1.f, 1.f, 1.f}, 1.f);
    for (size_t i = 0; i < picked.size(); ++i) {
      const auto & q = picked[i];
      geometry_msgs::msg::Point pt;
      pt.x = q.pose.x;
      pt.y = q.pose.y;
      pt.z = 0.3;
      dots.points.push_back(pt);
      dots.colors.push_back(rgba(q.color, 1.0f));
      if (i < kMaxArrows) {
        Marker arrow = base("ticked hits heading", static_cast<int>(i), Marker::ARROW);
        arrow.pose.position.x = q.pose.x;
        arrow.pose.position.y = q.pose.y;
        arrow.pose.position.z = 0.3;
        arrow.pose.orientation.z = std::sin(q.pose.yaw / 2.0);
        arrow.pose.orientation.w = std::cos(q.pose.yaw / 2.0);
        arrow.scale.x = 0.8;
        arrow.scale.y = 0.1;
        arrow.scale.z = 0.1;
        arrow.color = rgba(q.color, 0.9f);
        out.markers.push_back(std::move(arrow));
      }
    }
    if (!dots.points.empty()) {
      out.markers.push_back(std::move(dots));
    }
  }

  if (selected) {
    const auto & p = selected->pose;
    Marker ring = base("selected hit", 0, Marker::CYLINDER);
    ring.pose.position.x = p.x;
    ring.pose.position.y = p.y;
    ring.pose.position.z = 0.05;
    ring.scale.x = ring.scale.y = 1.0;
    ring.scale.z = 0.02;
    ring.color = rgba(selected->color, 0.3f);
    out.markers.push_back(ring);

    Marker arrow = base("selected hit", 1, Marker::ARROW);
    arrow.pose.position.x = p.x;
    arrow.pose.position.y = p.y;
    arrow.pose.position.z = 0.3;
    arrow.pose.orientation.z = std::sin(p.yaw / 2.0);
    arrow.pose.orientation.w = std::cos(p.yaw / 2.0);
    arrow.scale.x = 0.9;
    arrow.scale.y = 0.12;
    arrow.scale.z = 0.12;
    arrow.color = rgba(selected->color, 1.0f);
    out.markers.push_back(arrow);

  }
  if (stats) {
    *stats = st;
  }
  return out;
}

double groupingCell(const std::vector<PlotPoint> & points)
{
  double cell = 0.5;
  std::unordered_set<int64_t> used;
  for (int pass = 0; pass < 12 && !points.empty(); ++pass, cell *= 2.0) {
    used.clear();
    for (const auto & p : points) {
      const int64_t ix = static_cast<int64_t>(std::floor(p.x / cell));
      const int64_t iy = static_cast<int64_t>(std::floor(p.y / cell));
      used.insert((ix * 73856093LL) ^ (iy * 19349663LL) ^ (p.rule * 83492791LL));
      if (used.size() > kMaxSpots) {
        break;  // too many already: coarser
      }
    }
    if (used.size() <= kMaxSpots) {
      return cell;
    }
  }
  return cell;
}

}  // namespace rviz_bag_navigator
