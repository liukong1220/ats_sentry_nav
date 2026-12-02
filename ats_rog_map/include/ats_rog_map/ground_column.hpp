// Copyright 2026

#ifndef ATS_ROG_MAP__GROUND_COLUMN_HPP_
#define ATS_ROG_MAP__GROUND_COLUMN_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <unordered_map>
#include <vector>

namespace ats_rog_map
{
enum class ColumnState {kUnknown, kFree, kTunnelFree, kOccupied};

struct GroundColumnConfig
{
  int min_observed{1};
  double voxel_resolution{0.05};
  double surface_max{0.10};
  double wall_span_min{0.20};
  double wall_ratio_min{0.80};
  double tunnel_span_min{0.24};
  double tunnel_span_max{0.40};
  double tunnel_ratio_max{0.55};
  double robot_height{0.255};
  double top_margin{0.05};
  double max_ground_slope{0.6};
  double ground_seed_radius{0.65};
  // Plane-fit residual limit and tolerated support inconsistency (m).
  double support_noise{0.005};
  // A plane enclosing the highest retained support in every XY patch within this
  // residual is accepted as the floor; lower scatter cannot increase headroom.
  double plane_residual_max{0.02};
  // Overhead plane semantics: non-floor returns of one flat board are fitted as a
  // plane; returns inside +-ceiling_plane_band are the board surface and are judged
  // at the plane height. Anything lower than the band stays an obstacle as measured.
  bool ceiling_plane_enabled{true};
  double ceiling_plane_band{0.015};
  int ceiling_plane_radius{2};            // columns, so a 5 x 5 window at 0.1 m
  int ceiling_plane_min_points{8};
  double ceiling_plane_min_inlier_ratio{0.6};
  double ceiling_plane_min_extent{0.30};  // m, inlier XY extent along both axes
  double ceiling_plane_max_slope{0.2};
  double ceiling_plane_max_sigma{0.008};  // m, inlier residual standard deviation
  // The connected floor under a board is one flat surface too. A trimmed plane fit
  // over the connected support returns (outliers beyond floor_plane_band dropped)
  // replaces the per-voxel extrema as the support estimate when it is well posed.
  bool floor_plane_enabled{true};
  double floor_plane_band{0.015};
  // O3: independent switch & multi-frame confirmation for TUNNEL_FREE columns under overhangs.
  bool tunnel_free_enabled{true};
  int tunnel_free_confirm_frames{2};
};

// Measured clearance of the lowest return above the connected support interval.
struct ColumnHeadroom
{
  double ceiling_low;
  double support_lower;
  double support_upper;
  // Support height used for the gate: the fitted plane when one encloses every
  // connected upper support within plane_residual_max, otherwise support_upper.
  double support_estimate;
  double headroom;  // ceiling_low - support_estimate, the quantity gated by the robot height
};

// All comparisons use the local connected ground, never the robot's plane.
ColumnState classifyGroundColumn(
  const std::vector<double> & occupied_z, int observed_count,
  std::optional<double> ground_z, const GroundColumnConfig & config,
  std::optional<std::size_t> occupied_voxel_count = std::nullopt);

// Fixed odom array of column evidence. Ground is the lowest surface connected
// to the robot's known supporting surface, with bounded slope. A floating
// plate cannot bootstrap its own ground; unsupported columns stay unknown.
class GroundColumnGrid
{
public:
  GroundColumnGrid(int width, int height, double resolution, double origin_x,
    double origin_y, GroundColumnConfig config);
  void observe(const std::vector<std::array<double, 3>> & points,
    const std::array<double, 3> & robot_ground);
  void observeBoundaryPoints(const std::vector<std::array<double, 3>> & points);
  struct CellEvaluation
  {
    ColumnState state{ColumnState::kUnknown};
    bool step_or_bump{false};
  };
  ColumnState state(int x, int y) const;
  CellEvaluation evaluateCell(int x, int y) const;
  bool columnEmpty(int x, int y) const {return !valid(x, y) || columns_[index(x, y)].empty();}
  std::optional<double> ground(int x, int y) const;
  void clear();
  // Return true when clearing changes connected support or its usability by
  // neighbouring columns, which must then re-evaluate cached free evidence.
  bool clearVoxel(const std::array<double, 3> & point);
  bool clearVoxel(const std::array<double, 3> & point, double ray_z);
  // ray is the sample where the ray crosses the voxel; its XY bounds the slope.
  // If protected_voxel is non-null, it is set to true only when an existing
  // ground-band voxel was kept because the ray passed above it.
  bool clearVoxel(const std::array<double, 3> & point, const std::array<double, 3> & ray,
    bool * protected_voxel = nullptr);
  void observeRayCell(int x, int y);
  // Diagnostic view of what state() compares against the gate; no new decision.
  std::optional<ColumnHeadroom> ceilingHeadroom(int x, int y) const;
  bool isDropOffStep(int x, int y) const;
  bool isRoughBump(int x, int y) const;
  bool hasOverhead(int x, int y) const;
  const std::vector<std::size_t> & lastUpdatedGroundIndices() const
  {
    return last_updated_ground_indices_;
  }
  std::size_t outOfRange() const {return out_of_range_;}
  const GroundColumnConfig & config() const {return config_;}

private:
  using Point = std::array<double, 3>;
  struct ReturnExtent
  {
    Point low;
    Point high;
    std::array<double, 4> xy_bounds;  // min x/y, max x/y of every retained return
    double z_sum{0.0};
    std::uint32_t count{0U};
    std::uint32_t last_frame{0U};
    double meanZ() const
    {
      return count > 0U ? z_sum / static_cast<double>(count) : 0.5 * (low[2] + high[2]);
    }
  };
  struct VoxelReturns : ReturnExtent
  {
    // At most 4 x 4 XY patches per column. Each patch encloses every return;
    // keep the height/XY association instead of one whole-cell Cartesian box.
    std::vector<std::pair<int, ReturnExtent>> patches;
  };
  static bool extendExtent(
    ReturnExtent & target, const ReturnExtent & source, bool accumulate_stats = true);
  static bool extendReturns(
    VoxelReturns & target, const VoxelReturns & source, bool accumulate_stats = true);
  // Bounds at the query XY, never a neighbouring column's unshifted height.
  // plane_z (optional) receives the fitted plane height at the query, or NaN
  // when no valid plane produced the bounds.
  std::optional<std::array<double, 2>> supportBounds(int x, int y,
    double query_x, double query_y, double * plane_z = nullptr) const;
  struct SupportInterval
  {
    double lower;
    double upper;     // conservative: never below any admissible floor
    double estimate;  // plane height (max over the voxel XY extent), else upper
    bool planar{false};
  };
  // Overhead plane z = c + a (x - x0) + b (y - y0) fitted to the non-floor returns
  // around a column. Valid only for a single flat surface (e.g. a tunnel board).
  struct CeilingPlane
  {
    double x0, y0, c, a, b;
    double tol{0.0};  // inlier limit of the fit: only returns this close are the board
    double at(double x, double y) const {return c + a * (x - x0) + b * (y - y0);}
  };
  struct SupportPlane
  {
    CeilingPlane plane;
    std::vector<std::array<double, 2>> hull;
  };
  std::optional<SupportPlane> fitSupportPlane(
    const VoxelReturns * const * supports, std::size_t count) const;
  std::optional<CeilingPlane> ceilingPlane(int x, int y) const;
  std::optional<CeilingPlane> floorPlane(int x, int y) const;
  std::optional<CeilingPlane> robustPlane(
    const std::vector<std::array<double, 3>> & points, double band, double max_slope) const;
  // Height used for the gate: the plane when the return is within the fit's own
  // inlier tolerance (the board surface), else the raw return.
  static double snapToPlane(
    const std::optional<CeilingPlane> & plane, const std::array<double, 3> & p, double band);
  // Clearance of a voxel whose stored extremes both lie on the ceiling plane:
  // min over the voxel XY corners of (ceiling plane - floor plane), same XY for both.
  std::optional<double> boardClearance(
    int x, int y, const ReturnExtent & evidence, const std::optional<CeilingPlane> & ceiling) const;
  std::optional<SupportInterval> voxelSupportInterval(int x, int y,
    const ReturnExtent & evidence) const;
  bool hasDisconnectedLowerReturn(int x, int y) const;
  CellEvaluation rawStateEval(int x, int y) const;
  ColumnState rawState(int x, int y) const;
  bool valid(int x, int y) const;
  std::size_t index(int x, int y) const;
  void markFrameTouched(std::size_t i);
  void invalidateSupportPlanes3x3(int x, int y);
  int width_;
  int height_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  GroundColumnConfig config_;
  std::vector<std::map<int, VoxelReturns>> columns_;
  std::vector<std::optional<VoxelReturns>> ground_;
  std::vector<bool> ray_observed_;
  std::vector<bool> frame_touched_;
  std::vector<std::size_t> frame_touched_indices_;
  std::vector<std::size_t> cleared_ground_indices_;
  std::vector<std::size_t> last_updated_ground_indices_;
  std::vector<unsigned char> bfs_queued_;
  std::vector<unsigned char> observed_scratch_;
  std::vector<unsigned int> tunnel_free_observations_;
  // GroundColumnGrid is owned by the serialized odom-layer integration. These
  // caches are incrementally invalidated whenever ground/column evidence changes.
  mutable std::unordered_map<std::size_t, std::vector<SupportPlane>> support_planes_;
  mutable std::unordered_map<std::size_t, std::optional<CeilingPlane>> floor_planes_;
  mutable std::unordered_map<std::size_t, std::optional<CeilingPlane>> ceiling_planes_;
  mutable std::unordered_map<std::size_t, CellEvaluation> raw_state_cache_;
  std::size_t out_of_range_{0};
  std::uint32_t frame_counter_{0U};
};
}  // namespace ats_rog_map
#endif  // ATS_ROG_MAP__GROUND_COLUMN_HPP_
