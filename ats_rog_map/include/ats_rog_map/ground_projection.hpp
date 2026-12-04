// Copyright 2026

#ifndef ATS_ROG_MAP__GROUND_PROJECTION_HPP_
#define ATS_ROG_MAP__GROUND_PROJECTION_HPP_

#include <cstdint>
#include <functional>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"

namespace ats_rog_map
{

/// In-process request for one ground projection of the ROGMap state.
struct GroundProjectionRequest
{
  // Absolute Z obstacle height band in the ROGMap frame.
  float min_height{0.0F};
  float max_height{0.0F};
  // Requested XY resolution. The map never samples finer than its occupancy map.
  float resolution{0.0F};
  // Use the ground-relative, ray-cleared global odom layer cropped to the
  // configured computation window. False keeps the raw Z projection.
  bool use_odom_layer{false};
  // Zero disables identity checking. Mapping callers set both.
  std::uint64_t expected_odom_instance_id{0};
  std::uint64_t expected_odom_epoch{0};
  // Optional Stage A odom-frame projection plane compensation for map->odom (z, roll, pitch) drift:
  // keeps the projection slice anchored to physical map elevation across the whole arena:
  //   z_odom(x, y) = (h + map_plane_z_offset - map_plane_r20 * x - map_plane_r21 * y) / map_plane_r22
  bool use_map_plane_height{false};
  float map_plane_z_offset{0.0F};
  float map_plane_r20{0.0F};
  float map_plane_r21{0.0F};
  float map_plane_r22{1.0F};
};

/// One immutable ground projection. Field names match the former
/// GetRogMapProjection service response so the planning publisher reads them unchanged.
struct GroundProjection
{
  // 0 free, 100 raw occupied, -1 unknown. Downstream owns metric clearance/inflation.
  nav_msgs::msg::OccupancyGrid occupancy_grid;
  // Optional coarse global occupancy layer (40 x 30 m persistent odom layer, e.g. 0.20 m)
  // captured atomically with occupancy_grid in mapless/odom-layer mode; no global ESDF.
  nav_msgs::msg::OccupancyGrid global_occupancy_grid;
  // Optional aligned mask (100 = multi-frame confirmed TUNNEL_FREE column, 0 otherwise).
  nav_msgs::msg::OccupancyGrid tunnel_free_grid;
  std::uint64_t generation{0};
  std::uint64_t odom_instance_id{0};
  std::uint64_t odom_epoch{0};
  bool odom_layer_included{false};
  bool ready{false};
  bool stale{true};
  // Row-major, metric signed distance. Positive free, negative occupied, NaN unknown.
  std::vector<float> signed_distance;
  // Row-major gradient in occupancy_grid.header.frame_id. Unknown cells are NaN.
  std::vector<float> gradient_x;
  std::vector<float> gradient_y;
};

/// Computes a projection synchronously. Must be safe to call from a thread other
/// than the map node's executor threads.
using GroundProjectionProvider =
  std::function<void(const GroundProjectionRequest &, GroundProjection &)>;

}  // namespace ats_rog_map

#endif  // ATS_ROG_MAP__GROUND_PROJECTION_HPP_
