// SPDX-License-Identifier: Apache-2.0
#ifndef RVIZ_BAG_NAVIGATOR__MAP_PLOT_HPP_
#define RVIZ_BAG_NAVIGATOR__MAP_PLOT_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rosbag2_cpp/reader.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rviz_bag_navigator
{

/// Where the robot was (in the map frame) at a bag receive time.
struct PoseSample
{
  int64_t t_ns;
  double x;
  double y;
  double yaw;
};

/// The robot's path through one bag, sampled at most every kPoseStepNs.
struct PoseTrack
{
  std::string frame;        // fixed frame the poses are in (e.g. "map")
  std::string source;       // "TF map -> base_link", or the pose topic used
  std::string error;        // why there are no samples
  std::vector<PoseSample> samples;  // by time

  /// Pose at bag time `t_ns` (interpolated), or nothing if no sample is within `max_gap_ns`.
  std::optional<PoseSample> at(int64_t t_ns, int64_t max_gap_ns = 3000000000LL) const;
};

/// Reads the bag's /tf + /tf_static (and pose topics as a fallback) and returns the robot's
/// path in `fixed_frame`. `robot_frame` empty: base_footprint, else base_link.
/// Streams the bag with a bounded TF cache, so memory does not grow with the bag length.
PoseTrack buildPoseTrack(
  const std::function<std::unique_ptr<rosbag2_cpp::Reader>()> & open_reader,
  const std::map<std::string, std::string> & topic_types,
  const std::string & fixed_frame, const std::string & robot_frame,
  const std::atomic<bool> & cancel, std::atomic<uint64_t> * done);

struct PlotPoint
{
  double x;
  double y;
  int rule;
};

struct PlotColor
{
  float r{1}, g{1}, b{1};
};

/// The hit picked in the results list: a ring and an arrow (which way the robot faced).
/// No 3D text: RViz draws it poorly (and upside down in some views); the panel shows it.
struct PlotSelected
{
  PoseSample pose;
  PlotColor color;
  std::string text;
};

struct PlotStats
{
  size_t points{0};
  size_t spots{0};       // markers after grouping
  double cell_m{0.0};    // grouping distance used
  size_t path_points{0};
};

/// Markers for RViz: the robot path (thin, decimated), the hits of each plotted rule grouped
/// on a grid (one sphere per occupied cell, bigger for more hits), and
/// the selected hit. The grid coarsens until at most kMaxSpots markers remain, so a search
/// with thousands of hits stays light for RViz and readable on the map.
/// `picked`: hits ticked one by one in the list, each its own marker (never grouped), with
/// an arrow for the robot's heading. `selected`: the one picked in the list, ringed.
/// `cell_m` > 0: group on that grid (stable across calls), else chosen from `points`.
/// Starts with a DELETEALL, so publishing it replaces what was shown.
visualization_msgs::msg::MarkerArray buildMapMarkers(
  const std::string & frame, const std::vector<PoseSample> & path,
  const std::vector<PlotPoint> & points, const std::vector<PlotColor> & rule_colors,
  const std::vector<PlotSelected> & picked, const std::optional<PlotSelected> & selected,
  PlotStats * stats, double cell_m = 0.0);

/// Grouping distance for buildMapMarkers: 0.5 m, doubled until `points` fit in kMaxSpots.
double groupingCell(const std::vector<PlotPoint> & points);

}  // namespace rviz_bag_navigator

#endif  // RVIZ_BAG_NAVIGATOR__MAP_PLOT_HPP_
