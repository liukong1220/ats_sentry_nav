// Copyright 2026

#include "ats_rog_map/odom_layer_integration.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <limits>
#include <unordered_set>

namespace ats_rog_map
{
namespace
{
using Point = std::array<double, 3>;
using Key = std::array<int, 3>;
using Hash = OdomVoxelKeyHash;
Key key(const Point & p, double r)
{
  return {static_cast<int>(std::floor(p[0] / r)),
    static_cast<int>(std::floor(p[1] / r)), static_cast<int>(std::floor(p[2] / r))};
}

// Two bits per voxel replace hundreds of thousands of individually allocated
// hash nodes each frame. Bounds include both ray ends; the straight segment
// cannot leave their axis-aligned box. Large/outlier boxes use the exact sparse
// representation instead, bounding temporary dense storage to 32 MiB.
class RayFrameMask
{
public:
  RayFrameMask(const std::vector<Point> & points, const Point & sensor, double r)
  {
    minimum_ = key(sensor, r);
    Key maximum = minimum_;
    for (const auto & p : points) {
      const auto k = key(p, r);
      for (int a = 0; a < 3; ++a) {
        minimum_[a] = std::min(minimum_[a], k[a]);
        maximum[a] = std::max(maximum[a], k[a]);
      }
    }
    maximum_ = maximum;
    constexpr std::size_t max_voxels = 128U * 1024U * 1024U;
    std::size_t size = 1;
    for (int a = 0; a < 3; ++a) {
      dimensions_[a] = static_cast<std::size_t>(
        static_cast<std::int64_t>(maximum[a]) - minimum_[a] + 1);
      if (dimensions_[a] > max_voxels / size) {size = 0; break;}
      size *= dimensions_[a];
    }
    if (size > 0) {words_.resize((size + 63U) / 64U);}
    else {
      endpoints_.reserve(points.size());
      traversed_.reserve(points.size() * 64U);
    }
    for (const auto & p : points) {
      const auto k = key(p, r);
      bool is_new_endpoint = false;
      if (words_.empty()) {
        is_new_endpoint = endpoints_.insert(k).second;
      } else {
        const auto i = index(k);
        auto & ep = words_[i / 64U].endpoints;
        const auto bit = std::uint64_t{1} << (i % 64U);
        is_new_endpoint = (ep & bit) == 0;
        ep |= bit;
      }
      if (is_new_endpoint) {
        unique_endpoints_.push_back(p);
      }
    }
  }

  const std::vector<Point> & uniqueEndpoints() const {return unique_endpoints_;}

  bool canClear(const Key & k) const
  {
    if (words_.empty()) {
      return !endpoints_.count(k) && !traversed_.count(k);
    }
    const auto i = index(k);
    const auto & word = words_[i / 64U];
    const auto bit = std::uint64_t{1} << (i % 64U);
    return ((word.endpoints | word.traversed) & bit) == 0;
  }

  void markCleared(const Key & k)
  {
    if (words_.empty()) {
      traversed_.insert(k);
    } else {
      const auto i = index(k);
      words_[i / 64U].traversed |= std::uint64_t{1} << (i % 64U);
    }
    ++visited_;
  }

  bool clearOnce(const Key & k)
  {
    if (!canClear(k)) {return false;}
    markCleared(k);
    return true;
  }

  void addCandidate(const Key & k)
  {
    for (int a = 0; a < 3; ++a) {
      if (k[a] < minimum_[a] || k[a] > maximum_[a]) {return;}
    }
    if (words_.empty()) {traversed_.insert(k); return;}
    const auto i = index(k);
    words_[i / 64U].traversed |= std::uint64_t{1} << (i % 64U);
  }

  bool candidate(const Key & k) const
  {
    if (words_.empty()) {return traversed_.count(k) && !endpoints_.count(k);}
    const auto i = index(k);
    const auto & word = words_[i / 64U];
    return ((word.traversed & ~word.endpoints) & (std::uint64_t{1} << (i % 64U))) != 0;
  }

  void removeCandidate(const Key & k)
  {
    if (words_.empty()) {traversed_.erase(k); return;}
    const auto i = index(k);
    words_[i / 64U].traversed &= ~(std::uint64_t{1} << (i % 64U));
  }

  std::size_t visited() const {return visited_;}

private:
  std::size_t index(const Key & k) const
  {
    return static_cast<std::size_t>(static_cast<std::int64_t>(k[0]) - minimum_[0]) +
           dimensions_[0] * (
      static_cast<std::size_t>(static_cast<std::int64_t>(k[1]) - minimum_[1]) +
      dimensions_[1] * static_cast<std::size_t>(static_cast<std::int64_t>(k[2]) - minimum_[2]));
  }
  struct Word {std::uint64_t endpoints{0}, traversed{0};};
  Key minimum_{}, maximum_{};
  std::array<std::size_t, 3> dimensions_{};
  std::vector<Word> words_;
  std::unordered_set<Key, Hash> endpoints_, traversed_;
  std::vector<Point> unique_endpoints_;
  std::size_t visited_{0};
};

// Amanatides-Woo traversal. A return is the occlusion boundary: never visit
// its endpoint voxel or extend a ray beyond it. Equal boundary times advance
// together, excluding voxels touched only at a zero-area corner.
template<class Visit>
void ray(const Point & start, const Point & end, double r, Visit visit)
{
  auto k = key(start, r);
  const auto target = key(end, r);
  std::array<int, 3> step{};
  Point next{}, delta{};
  for (int a = 0; a < 3; ++a) {
    const double d = end[a] - start[a];
    step[a] = d > 0 ? 1 : (d < 0 ? -1 : 0);
    delta[a] = step[a] == 0 ? std::numeric_limits<double>::infinity() : r / std::abs(d);
    next[a] = step[a] == 0 ? delta[a] :
      ((k[a] + (step[a] > 0 ? 1 : 0)) * r - start[a]) / d;
  }
  for (int iteration = 0; k != target && iteration < 10000; ++iteration) {
    const double t = std::min({next[0], next[1], next[2]});
    if (!std::isfinite(t) || t > 1.0) {break;}
    visit(k, Point{start[0] + (end[0] - start[0]) * std::max(0.0, t - 1e-8),
      start[1] + (end[1] - start[1]) * std::max(0.0, t - 1e-8),
      start[2] + (end[2] - start[2]) * std::max(0.0, t - 1e-8)});
    for (int a = 0; a < 3; ++a) {
      if (next[a] <= t + 1e-10) {k[a] += step[a]; next[a] += delta[a];}
    }
  }
}
}  // namespace

OdomLayerFrameStats integrateOdomLayerFrame(
  OdomLayerStore & layer, GroundColumnGrid & columns, const std::vector<Point> & points,
  const Point & sensor, const Point & robot_ground, double stamp, double frame_dt)
{
  const auto begin = std::chrono::steady_clock::now();
  OdomLayerFrameStats stats;
  const auto & c = layer.config();
  const auto & gc = columns.config();
  const double r = std::min(gc.voxel_resolution, c.cloud_resolution);
  const auto cell_count = static_cast<std::size_t>(c.width) * c.height;
  thread_local std::vector<unsigned char> flags;
  thread_local std::vector<double> ground_cache;
  thread_local std::vector<double> post_ground_cache;
  thread_local std::vector<unsigned char> post_ground_done;
  if (flags.size() != cell_count) {
    flags.assign(cell_count, 0U);
    ground_cache.assign(cell_count, std::numeric_limits<double>::quiet_NaN());
    post_ground_cache.assign(cell_count, std::numeric_limits<double>::quiet_NaN());
    post_ground_done.assign(cell_count, 0U);
  }
  std::vector<std::size_t> touched;
  std::vector<std::size_t> dirty_indices;
  touched.reserve(std::min(cell_count, points.size() * 8U));
  dirty_indices.reserve(std::min(cell_count, points.size() * 8U));
  const auto mark_dirty = [&](std::size_t i) {
      if (!(flags[i] & 128U)) {flags[i] |= 128U; dirty_indices.push_back(i);}
    };
  const auto touch = [&](std::size_t i) {
      mark_dirty(i);
      if (!(flags[i] & 2U)) {flags[i] |= 2U; touched.push_back(i);}
    };
  std::vector<Point> valid;
  valid.reserve(points.size());
  for (const auto & p : points) {
    if (!std::all_of(p.begin(), p.end(), [](double v) {return std::isfinite(v);})) {continue;}
    valid.push_back(p);
  }
  const bool sensor_valid = std::all_of(sensor.begin(), sensor.end(), [](double v) {return std::isfinite(v);});
  // A nonfinite sensor has no rays, so it must not enter voxel indexing.
  RayFrameMask mask(valid, sensor_valid ? sensor : Point{}, r);
  RayFrameMask cloud_mask(valid, sensor_valid ? sensor : Point{}, c.cloud_resolution);
  const auto ray_candidates = layer.rayClearCandidates(stamp);
  const bool has_cloud_candidates = !ray_candidates.empty();
  for (const auto & k : ray_candidates) {cloud_mask.addCandidate(k);}
  const auto prepared = std::chrono::steady_clock::now();
  if (sensor_valid) {
    // Ray clearing only needs to traverse within active local sensing/clearing range (<= 10 m,
    // covering the entire 12x12 m local planning window + generous margin); distant endpoints
    // beyond 10 m are still observed into the global map below without wasting 400+ ray steps.
    constexpr double kMaxRayClearRangeM = 10.0;
    for (const auto & p : mask.uniqueEndpoints()) {
      Point ray_end = p;
      const double rdx = p[0] - sensor[0];
      const double rdy = p[1] - sensor[1];
      const double rdz = p[2] - sensor[2];
      const double rdist = std::sqrt(rdx * rdx + rdy * rdy + rdz * rdz);
      if (rdist > kMaxRayClearRangeM) {
        const double scale = kMaxRayClearRangeM / rdist;
        ray_end = Point{
          sensor[0] + rdx * scale,
          sensor[1] + rdy * scale,
          sensor[2] + rdz * scale};
      }
      const auto clear_cloud = [&](const Key & k) {
          if (!has_cloud_candidates || !cloud_mask.candidate(k)) {return;}
          const Point center{(k[0] + 0.5) * c.cloud_resolution,
            (k[1] + 0.5) * c.cloud_resolution, (k[2] + 0.5) * c.cloud_resolution};
          layer.clearCloudVoxelAlongRay(center, sensor, p, stamp);
          // A grazing miss remains a candidate for every subsequent ray.
          // No new cloud point is inserted until all rays are finished.
          if (!layer.hasRayClearCandidate(center, stamp)) {cloud_mask.removeCandidate(k);}
        };
      const auto clear_column = [&](const Key & k, const Point & actual) {
        const int x = static_cast<int>(std::floor((actual[0] - c.origin_x) / c.resolution));
        const int y = static_cast<int>(std::floor((actual[1] - c.origin_y) / c.resolution));
        if (!layer.validCell(x, y)) {return;}
        if (has_cloud_candidates && r == c.cloud_resolution) {clear_cloud(k);}
        const auto i = layer.index(x, y);
        if (!(flags[i] & 16U)) {
          if (!(flags[i] & 1U)) {
            mark_dirty(i);
            flags[i] |= 1U;
            if (const auto ground = columns.ground(x, y)) {ground_cache[i] = *ground;}
          }
          const double ground = ground_cache[i];
          if (actual[2] >= ground + gc.surface_max &&
            actual[2] <= ground + gc.robot_height + gc.top_margin)
          {
            columns.observeRayCell(x, y);
            flags[i] |= 16U;
            const auto * lc = layer.cell(x, y);
            const bool stable_free = lc != nullptr &&
              (lc->state == OdomCellState::kTunnelFree ||
               (lc->state == OdomCellState::kFree && !columns.hasOverhead(x, y)));
            if (!stable_free) {
              touch(i);
            } else {
              stats.ray_cleared_cells += layer.observeFree(x, y, stamp, frame_dt) ? 1U : 0U;
              ++stats.non_obstacle;
            }
          }
        }
        if (!mask.canClear(k)) {return;}
        if (columns.columnEmpty(x, y)) {
          mask.markCleared(k);
          return;
        }
        const Point center{(k[0] + 0.5) * r, (k[1] + 0.5) * r, (k[2] + 0.5) * r};
        bool protected_voxel = false;
        const bool support_changed = columns.clearVoxel(center, actual, &protected_voxel);
        if (!protected_voxel) {mask.markCleared(k);}
        if (support_changed) {
           for (int dy = -1; dy <= 1; ++dy) {
             for (int dx = -1; dx <= 1; ++dx) {
               if (layer.validCell(x + dx, y + dy)) {
                 const auto neighbour = layer.index(x + dx, y + dy);
                 flags[neighbour] &= static_cast<unsigned char>(~1U);
                 ground_cache[neighbour] = std::numeric_limits<double>::quiet_NaN();
                 touch(neighbour);
               }
             }
           }
         }
        };
      ray(sensor, ray_end, r, clear_column);
      if (has_cloud_candidates && r != c.cloud_resolution) {
        // Different voxel resolutions require their own boundary traversal;
        // a fine voxel centre can lie in a different coarse voxel than the ray.
        ray(sensor, ray_end, c.cloud_resolution, [&](const Key & k, const Point &) {clear_cloud(k);});
      }
    }
  }
  const auto rays_done = std::chrono::steady_clock::now();
  // Protect already-verified tunnel_free / footprint-traversed free cells from long-range
  // (> 4.0 m) grazing pitch lever-arm noise (e.g. 0.003 rad * 7 m = 21 mm) in the upper
  // near-ceiling band (> robot_height - 0.055 m). Lower-body obstacles (<= 0.187 m above
  // ground) and all close-range scans (<= 4.0 m) remain completely unfiltered.
  std::vector<Point> column_points;
  column_points.reserve(valid.size());
  const double upper_band_rel_z = gc.robot_height - 0.055;
  constexpr double kDistantCeilingRangeSq = 4.0 * 4.0;
  for (const auto & p : valid) {
    if (sensor_valid) {
      const int x = static_cast<int>(std::floor((p[0] - c.origin_x) / c.resolution));
      const int y = static_cast<int>(std::floor((p[1] - c.origin_y) / c.resolution));
      if (layer.validCell(x, y)) {
        const auto * lc = layer.cell(x, y);
        const bool verified_clear = lc != nullptr &&
          (lc->state == OdomCellState::kTunnelFree ||
          (lc->state == OdomCellState::kFree && lc->footprint_traversed));
        if (verified_clear) {
          const double dxy_sq =
            (p[0] - sensor[0]) * (p[0] - sensor[0]) +
            (p[1] - sensor[1]) * (p[1] - sensor[1]);
          if (dxy_sq > kDistantCeilingRangeSq) {
            const auto g = columns.ground(x, y);
            if (g.has_value() && p[2] > *g + upper_band_rel_z) {
              continue;
            }
          }
        }
      }
    }
    column_points.push_back(p);
  }
  columns.observe(column_points, robot_ground);
  const int shadow_r = std::max(
    2, std::min(5, static_cast<int>(std::lround(0.25 / c.resolution))));
  for (const auto gi : columns.lastUpdatedGroundIndices()) {
    flags[gi] |= 16U;
    touch(gi);
    const int gx = static_cast<int>(gi % c.width);
    const int gy = static_cast<int>(gi / c.width);
    const int axes[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
    for (const auto & axis : axes) {
      for (int dir : {-1, 1}) {
        for (int s = 1; s <= shadow_r; ++s) {
          const int nx = gx + axis[0] * dir * s;
          const int ny = gy + axis[1] * dir * s;
          if (!layer.validCell(nx, ny)) {break;}
          if (columns.ground(nx, ny).has_value()) {break;}
          touch(layer.index(nx, ny));
        }
      }
    }
  }
  const auto ground_done = std::chrono::steady_clock::now();
  std::vector<Point> boundary_back_points;
  for (const auto & p : column_points) {
    const int x = static_cast<int>(std::floor((p[0] - c.origin_x) / c.resolution));
    const int y = static_cast<int>(std::floor((p[1] - c.origin_y) / c.resolution));
    if (!layer.validCell(x, y)) {
      ++stats.out_of_range;
      if (!stats.out_of_range_sample) {stats.out_of_range_sample = p;}
      continue;
    }
    const auto i = layer.index(x, y);
    flags[i] |= 16U;
    touch(i);
    // A new support sample can change the fit/bounds in adjacent columns even
    // when no endpoint lands there this frame. Revoke their stale free too.
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (layer.validCell(x + dx, y + dy)) {touch(layer.index(x + dx, y + dy));}
      }
    }
    const int rough_stride = std::max(1, static_cast<int>(std::lround(0.15 / c.resolution)));
    for (int s = 2; s <= rough_stride; ++s) {
      const int offs[4][2] = {{-s, 0}, {s, 0}, {0, -s}, {0, s}};
      for (const auto & o : offs) {
        if (layer.validCell(x + o[0], y + o[1])) {touch(layer.index(x + o[0], y + o[1]));}
      }
    }
    if (!post_ground_done[i]) {
      post_ground_done[i] = 1U;
      if (const auto ground = columns.ground(x, y)) {post_ground_cache[i] = *ground;}
    }
    if (std::isfinite(post_ground_cache[i]) && p[2] > post_ground_cache[i] + gc.surface_max) {
      flags[i] |= 4U;
      // A solid obstacle front face lying within 1 cm of a cell boundary (e.g. from LIO
      // sub-centimeter offset) extends inward along the horizontal ray direction. Observe
      // a 1 cm inward sample strictly within the robot obstacle height band so the obstacle's
      // own cell is marked on the first scan while remaining ray-clearable at the same Z.
      if (p[2] <= post_ground_cache[i] + gc.robot_height + gc.top_margin) {
        const double rdx = p[0] - sensor[0];
        const double rdy = p[1] - sensor[1];
        const double rdxy = std::hypot(rdx, rdy);
        if (rdxy > 0.10) {
          const Point p_back{p[0] + 0.01 * (rdx / rdxy), p[1] + 0.01 * (rdy / rdxy), p[2]};
          const int bx = static_cast<int>(std::floor((p_back[0] - c.origin_x) / c.resolution));
          const int by = static_cast<int>(std::floor((p_back[1] - c.origin_y) / c.resolution));
          if ((bx != x || by != y) && layer.validCell(bx, by)) {
            boundary_back_points.push_back(p_back);
            const auto bi = layer.index(bx, by);
            flags[bi] |= 16U | 4U;
            touch(bi);
          }
        }
      }
    }
    layer.observePoint(p, stamp, frame_dt);
  }
  if (!boundary_back_points.empty()) {
    columns.observeBoundaryPoints(boundary_back_points);
  }
  for (const auto i : touched) {
    const int x = static_cast<int>(i % c.width), y = static_cast<int>(i / c.width);
    const auto eval = columns.evaluateCell(x, y);
    const auto state = eval.state;
    if (!(flags[i] & 16U)) {
      if (state == ColumnState::kOccupied && eval.step_or_bump) {
        layer.observeHit(x, y, stamp, frame_dt);
      } else if (state == ColumnState::kTunnelFree) {
        stats.ray_cleared_cells += layer.observeTunnelFree(x, y, stamp, frame_dt) ? 1U : 0U;
        ++stats.non_obstacle;
      } else if (state != ColumnState::kFree) {
        layer.invalidateFree(x, y, stamp);
      }
      continue;
    }
    if (state == ColumnState::kOccupied) {
      if ((flags[i] & 4U) || eval.step_or_bump) {
        layer.observeHit(x, y, stamp, frame_dt);
      } else {
        layer.invalidateFree(x, y, stamp);
        layer.observeVisible(x, y, stamp);
      }
    }
    else if (state == ColumnState::kTunnelFree) {
      stats.ray_cleared_cells += layer.observeTunnelFree(x, y, stamp, frame_dt) ? 1U : 0U;
      ++stats.non_obstacle;
    }
    else if (state == ColumnState::kFree) {
      // Do not let grazing rays over a >robot_height wall/curb top (e.g. 0.34 m tunnel wall
      // while the robot is on the lower floor) overwrite a previously confirmed occupied wall.
      const auto * lc = layer.cell(x, y);
      const auto cg = columns.ground(x, y);
      const bool high_wall_top = lc != nullptr &&
        lc->state == OdomCellState::kOccupied &&
        std::isfinite(robot_ground[2]) && cg.has_value() &&
        *cg > robot_ground[2] + gc.robot_height;
      if (!high_wall_top) {
        stats.ray_cleared_cells += layer.observeFree(x, y, stamp, frame_dt) ? 1U : 0U;
        ++stats.non_obstacle;
      }
    }
    else {layer.invalidateFree(x, y, stamp);}
  }
  stats.ray_voxels = mask.visited();
  layer.tick(stamp);
  for (const auto i : dirty_indices) {
    flags[i] = 0U;
    ground_cache[i] = std::numeric_limits<double>::quiet_NaN();
    post_ground_cache[i] = std::numeric_limits<double>::quiet_NaN();
    post_ground_done[i] = 0U;
  }
  const auto end = std::chrono::steady_clock::now();
  stats.prepare_ms = 1000.0 * std::chrono::duration<double>(prepared - begin).count();
  stats.ray_ms = 1000.0 * std::chrono::duration<double>(rays_done - prepared).count();
  stats.ground_ms = 1000.0 * std::chrono::duration<double>(ground_done - rays_done).count();
  stats.evidence_ms = 1000.0 * std::chrono::duration<double>(end - ground_done).count();
  return stats;
}
}  // namespace ats_rog_map
