 

#include <algorithm>
#include <cmath>
#include <limits>
#include <math.h>
#include <memory>
#include <queue>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl/filters/voxel_grid.h"
#include "pcl/kdtree/kdtree_flann.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "terrain_analysis_ext/overhead_filter.hpp"
#include "terrain_analysis_ext/self_filter.hpp"
#include "terrain_analysis_ext/planar_lattice.hpp"
#include "terrain_slope_grid.hpp"

double scanVoxelSize = 0.1;
double decayTime = 10.0;
double noDecayDis = 0;
double clearingDis = 30.0;
bool clearingCloud = false;
bool useSorting = false;
double quantileZ = 0.25;
double vehicleHeight = 1.5;
int voxelPointUpdateThre = 100;
double voxelTimeUpdateThre = 2.0;
double lowerBoundZ = -1.5;
double upperBoundZ = 1.0;
double disRatioZ = 0.1;
bool checkTerrainConn = true;
double terrainUnderVehicle = -0.75;
double terrainConnThre = 0.5;
double ceilingFilteringThre = 2.0;
double localTerrainMapRadius = 4.0;
double traversabilityObstacleHeightThre = 0.18;
double traversabilitySafeHeightThre = 0.08;
double traversabilityOccupancyRatioThre = 0.45;
double traversabilityGroundConfidenceThre = 0.55;
double traversabilityHeightWeight = 0.55;
double traversabilityOccupancyWeight = 0.30;
double traversabilityGroundWeight = 0.15;
double traversabilityDebugHeightDiffCap = 0.30;
double traversabilityDebugOccupancyRatioCap = 1.0;
int traversabilityMinPointCount = 3;
// 相对本体素地面高于该值（m）的点是头顶面（悬空板/桥），不进体素高度统计，
// 因此不会触发硬障碍；取"车高 + 小于实测最小净空余量的余量"。0 = 关闭（实车默认）。
double traversabilityOverheadHeight = 0.0;
double selfFilterRadius = 0.0;
bool traversabilityUnknownAsOccupied = false;
bool publishTraversabilityDebugGrids = true;
double slopeGridMaxDeg = 45.0;
double slopeGentleDegThre = 8.0;
double slopeModerateDegThre = 15.0;
double slopeSteepDegThre = 25.0;
bool useSlopeAsObstacle = false;
double slopeObstacleDegThre = 28.0;
double loopRateHz = 100.0;

// terrain voxel parameters
float terrainVoxelSize = 2.0;
int terrainVoxelShiftX = 0;
int terrainVoxelShiftY = 0;
const int terrainVoxelWidth = 41;
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;
constexpr int kTerrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;

// Planar voxel parameters. The planar grid is the resolution at which the
// traversability and slope grids are published, so it also bounds how much a
// single coarse verdict can over-report against finer downstream layers. Both
// values are runtime parameters; the defaults reproduce the historical
// compile-time 0.4 m / 101-cell lattice exactly.
float planarVoxelSize = 0.4;
int planarVoxelWidth = 101;
int planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;
int planarVoxelNum = planarVoxelWidth * planarVoxelWidth;

pcl::PointCloud<pcl::PointXYZI>::Ptr
    laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr
    laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr
    laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr
    terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr
    terrainCloudElev(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr
    terrainCloudLocal(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloud[kTerrainVoxelNum];

int terrainVoxelUpdateNum[kTerrainVoxelNum] = {0};
float terrainVoxelUpdateTime[kTerrainVoxelNum] = {0};
std::vector<float> planarVoxelElev;
std::vector<int> planarVoxelConn;
std::vector<float> planarVoxelMaxRelHeight;
std::vector<float> planarVoxelMinZ;
std::vector<float> planarVoxelMaxZ;
std::vector<float> planarVoxelHeightDiff;
std::vector<float> planarVoxelOccupancyRatio;
std::vector<float> planarVoxelGroundConfidence;
std::vector<float> planarVoxelSlopeDeg;
std::vector<float> planarVoxelSlopeBand;
std::vector<int> planarVoxelPointCount;
std::vector<std::vector<float>> planarPointElev;
std::vector<std::vector<float>> planarCenterPointElev;
std::vector<double> planarOverheadSlabSum;
std::vector<int> planarOverheadSlabCount;
std::vector<float> planarSubOverheadMinZ;
std::vector<float> planarSubOverheadMaxZ;
std::vector<int> planarSubOverheadCount;
std::queue<int> planarVoxelQueue;

// Size every planar buffer from the resolved lattice. Called once before the
// first scan is processed; the per-cycle reset loop still clears the contents.
void resizePlanarVoxelBuffers() {
  planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;
  planarVoxelNum = planarVoxelWidth * planarVoxelWidth;
  planarVoxelElev.assign(planarVoxelNum, 0.0f);
  planarVoxelConn.assign(planarVoxelNum, 0);
  planarVoxelMaxRelHeight.assign(planarVoxelNum, 0.0f);
  planarVoxelMinZ.assign(planarVoxelNum, 0.0f);
  planarVoxelMaxZ.assign(planarVoxelNum, 0.0f);
  planarVoxelHeightDiff.assign(planarVoxelNum, 0.0f);
  planarVoxelOccupancyRatio.assign(planarVoxelNum, 0.0f);
  planarVoxelGroundConfidence.assign(planarVoxelNum, 0.0f);
  planarVoxelSlopeDeg.assign(planarVoxelNum, 0.0f);
  planarVoxelSlopeBand.assign(planarVoxelNum, 0.0f);
  planarVoxelPointCount.assign(planarVoxelNum, 0);
  planarPointElev.assign(planarVoxelNum, std::vector<float>());
  planarCenterPointElev.assign(planarVoxelNum, std::vector<float>());
  planarOverheadSlabSum.assign(planarVoxelNum, 0.0);
  planarOverheadSlabCount.assign(planarVoxelNum, 0);
  planarSubOverheadMinZ.assign(planarVoxelNum, std::numeric_limits<float>::infinity());
  planarSubOverheadMaxZ.assign(planarVoxelNum, -std::numeric_limits<float>::infinity());
  planarSubOverheadCount.assign(planarVoxelNum, 0);
}

double laserCloudTime = 0;
bool newlaserCloud = false;

double systemInitTime = 0;
bool systemInited = false;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

// 平面体素栅格的锚点，相位规则见 planar_lattice.hpp。
float planarAnchorX = 0, planarAnchorY = 0;

inline void updatePlanarAnchor() {
  planarAnchorX =
      terrain_analysis_ext::snapToVoxelCenter(vehicleX, planarVoxelSize);
  planarAnchorY =
      terrain_analysis_ext::snapToVoxelCenter(vehicleY, planarVoxelSize);
}

pcl::VoxelGrid<pcl::PointXYZI> downSizeFilter;
pcl::KdTreeFLANN<pcl::PointXYZI> kdtree;

// state estimation callback function
void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom) {
  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geoQuat = odom->pose.pose.orientation;
  tf2::Matrix3x3(tf2::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w))
      .getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x;
  vehicleY = odom->pose.pose.position.y;
  vehicleZ = odom->pose.pose.position.z;
}

// registered laser scan callback function
void laserCloudHandler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr laserCloud2) {
  laserCloudTime = rclcpp::Time(laserCloud2->header.stamp).seconds();

  if (!systemInited) {
    systemInitTime = laserCloudTime;
    systemInited = true;
  }

  laserCloud->clear();
  pcl::fromROSMsg(*laserCloud2, *laserCloud);

  pcl::PointXYZI point;
  laserCloudCrop->clear();
  int laserCloudSize = laserCloud->points.size();
  for (int i = 0; i < laserCloudSize; i++) {
    point = laserCloud->points[i];

    float pointX = point.x;
    float pointY = point.y;
    float pointZ = point.z;

    float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) +
                     (pointY - vehicleY) * (pointY - vehicleY));
    if (terrain_analysis_ext::insideSelfFilter(
            pointX, pointY, vehicleX, vehicleY, selfFilterRadius)) {
      continue;
    }
    if (pointZ - vehicleZ > lowerBoundZ - disRatioZ * dis &&
        pointZ - vehicleZ < upperBoundZ + disRatioZ * dis &&
        dis < terrainVoxelSize * (terrainVoxelHalfWidth + 1)) {
      point.x = pointX;
      point.y = pointY;
      point.z = pointZ;
      point.intensity = laserCloudTime - systemInitTime;
      laserCloudCrop->push_back(point);
    }
  }

  newlaserCloud = true;
}

// local terrain cloud callback function
void terrainCloudLocalHandler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr terrainCloudLocal2) {
  terrainCloudLocal->clear();
  pcl::fromROSMsg(*terrainCloudLocal2, *terrainCloudLocal);
}

// joystick callback function
void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy) {
  if (joy->buttons[5] > 0.5) {
    clearingCloud = true;
  }
}

// cloud clearing callback function
void clearingHandler(const std_msgs::msg::Float32::ConstSharedPtr dis) {
  clearingDis = dis->data;
  clearingCloud = true;
}

void resolvePlanarVoxelLattice(const std::shared_ptr<rclcpp::Node> & nh) {
  double planar_voxel_size = planarVoxelSize;
  int planar_voxel_width = planarVoxelWidth;
  nh->get_parameter("planarVoxelSize", planar_voxel_size);
  nh->get_parameter("planarVoxelWidth", planar_voxel_width);
  if (!(planar_voxel_size > 0.0) || !std::isfinite(planar_voxel_size)) {
    RCLCPP_WARN(nh->get_logger(),
                "planarVoxelSize %.3f is not positive; keeping %.3f m",
                planar_voxel_size, static_cast<double>(planarVoxelSize));
    planar_voxel_size = planarVoxelSize;
  }
  // The lattice is centred on the vehicle cell, so an odd width is required.
  if (planar_voxel_width < 3) {
    planar_voxel_width = 3;
  }
  if (planar_voxel_width > 601) {
    planar_voxel_width = 601;
  }
  if (planar_voxel_width % 2 == 0) {
    ++planar_voxel_width;
  }
  planarVoxelSize = static_cast<float>(planar_voxel_size);
  planarVoxelWidth = planar_voxel_width;
  resizePlanarVoxelBuffers();
  RCLCPP_INFO(nh->get_logger(),
              "planar grid: %d x %d cells at %.3f m (extent %.2f m)",
              planarVoxelWidth, planarVoxelWidth,
              static_cast<double>(planarVoxelSize),
              static_cast<double>(planarVoxelWidth) * planarVoxelSize);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto nh = rclcpp::Node::make_shared("terrainAnalysisExt");

  nh->declare_parameter<double>("scanVoxelSize", scanVoxelSize);
  nh->declare_parameter<double>("decayTime", decayTime);
  nh->declare_parameter<double>("noDecayDis", noDecayDis);
  nh->declare_parameter<double>("clearingDis", clearingDis);
  nh->declare_parameter<bool>("useSorting", useSorting);
  nh->declare_parameter<double>("quantileZ", quantileZ);
  nh->declare_parameter<double>("vehicleHeight", vehicleHeight);
  nh->declare_parameter<int>("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->declare_parameter<double>("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->declare_parameter<double>("lowerBoundZ", lowerBoundZ);
  nh->declare_parameter<double>("upperBoundZ", upperBoundZ);
  nh->declare_parameter<double>("disRatioZ", disRatioZ);
  nh->declare_parameter<bool>("checkTerrainConn", checkTerrainConn);
  nh->declare_parameter<double>("terrainUnderVehicle", terrainUnderVehicle);
  nh->declare_parameter<double>("terrainConnThre", terrainConnThre);
  nh->declare_parameter<double>("ceilingFilteringThre", ceilingFilteringThre);
  nh->declare_parameter<double>("localTerrainMapRadius", localTerrainMapRadius);
  nh->declare_parameter<double>("traversabilityObstacleHeightThre",
                                traversabilityObstacleHeightThre);
  nh->declare_parameter<double>("traversabilitySafeHeightThre",
                                traversabilitySafeHeightThre);
  nh->declare_parameter<double>("traversabilityOccupancyRatioThre",
                                traversabilityOccupancyRatioThre);
  nh->declare_parameter<double>("traversabilityGroundConfidenceThre",
                                traversabilityGroundConfidenceThre);
  nh->declare_parameter<double>("traversabilityHeightWeight",
                                traversabilityHeightWeight);
  nh->declare_parameter<double>("traversabilityOccupancyWeight",
                                traversabilityOccupancyWeight);
  nh->declare_parameter<double>("traversabilityGroundWeight",
                                traversabilityGroundWeight);
  nh->declare_parameter<double>("traversabilityDebugHeightDiffCap",
                                traversabilityDebugHeightDiffCap);
  nh->declare_parameter<double>("traversabilityDebugOccupancyRatioCap",
                                traversabilityDebugOccupancyRatioCap);
  nh->declare_parameter<int>("traversabilityMinPointCount",
                             traversabilityMinPointCount);
  nh->declare_parameter<double>("selfFilterRadius", selfFilterRadius);
  nh->declare_parameter<double>("traversabilityOverheadHeight",
                                traversabilityOverheadHeight);
  nh->declare_parameter<bool>("traversabilityUnknownAsOccupied",
                              traversabilityUnknownAsOccupied);
  nh->declare_parameter<bool>("publishTraversabilityDebugGrids",
                              publishTraversabilityDebugGrids);
  nh->declare_parameter<double>("slopeGridMaxDeg", slopeGridMaxDeg);
  nh->declare_parameter<double>("slopeGentleDegThre", slopeGentleDegThre);
  nh->declare_parameter<double>("slopeModerateDegThre", slopeModerateDegThre);
  nh->declare_parameter<double>("slopeSteepDegThre", slopeSteepDegThre);
  nh->declare_parameter<bool>("useSlopeAsObstacle", useSlopeAsObstacle);
  nh->declare_parameter<double>("slopeObstacleDegThre", slopeObstacleDegThre);
  nh->declare_parameter<double>("planarVoxelSize", planarVoxelSize);
  nh->declare_parameter<int>("planarVoxelWidth", planarVoxelWidth);
  nh->declare_parameter<double>("loop_rate_hz", loopRateHz);

  nh->get_parameter("scanVoxelSize", scanVoxelSize);
  nh->get_parameter("decayTime", decayTime);
  nh->get_parameter("noDecayDis", noDecayDis);
  nh->get_parameter("clearingDis", clearingDis);
  nh->get_parameter("useSorting", useSorting);
  nh->get_parameter("quantileZ", quantileZ);
  nh->get_parameter("vehicleHeight", vehicleHeight);
  nh->get_parameter("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->get_parameter("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->get_parameter("lowerBoundZ", lowerBoundZ);
  nh->get_parameter("upperBoundZ", upperBoundZ);
  nh->get_parameter("disRatioZ", disRatioZ);
  nh->get_parameter("checkTerrainConn", checkTerrainConn);
  nh->get_parameter("terrainUnderVehicle", terrainUnderVehicle);
  nh->get_parameter("terrainConnThre", terrainConnThre);
  nh->get_parameter("ceilingFilteringThre", ceilingFilteringThre);
  nh->get_parameter("localTerrainMapRadius", localTerrainMapRadius);
  nh->get_parameter("traversabilityObstacleHeightThre",
                    traversabilityObstacleHeightThre);
  nh->get_parameter("traversabilitySafeHeightThre", traversabilitySafeHeightThre);
  nh->get_parameter("traversabilityOccupancyRatioThre",
                    traversabilityOccupancyRatioThre);
  nh->get_parameter("traversabilityGroundConfidenceThre",
                    traversabilityGroundConfidenceThre);
  nh->get_parameter("traversabilityHeightWeight", traversabilityHeightWeight);
  nh->get_parameter("traversabilityOccupancyWeight",
                    traversabilityOccupancyWeight);
  nh->get_parameter("traversabilityGroundWeight", traversabilityGroundWeight);
  nh->get_parameter("traversabilityDebugHeightDiffCap",
                    traversabilityDebugHeightDiffCap);
  nh->get_parameter("traversabilityDebugOccupancyRatioCap",
                    traversabilityDebugOccupancyRatioCap);
  nh->get_parameter("traversabilityMinPointCount",
                    traversabilityMinPointCount);
  nh->get_parameter("selfFilterRadius", selfFilterRadius);
  nh->get_parameter("traversabilityOverheadHeight",
                    traversabilityOverheadHeight);
  nh->get_parameter("traversabilityUnknownAsOccupied",
                    traversabilityUnknownAsOccupied);
  nh->get_parameter("publishTraversabilityDebugGrids",
                    publishTraversabilityDebugGrids);
  nh->get_parameter("slopeGridMaxDeg", slopeGridMaxDeg);
  nh->get_parameter("slopeGentleDegThre", slopeGentleDegThre);
  nh->get_parameter("slopeModerateDegThre", slopeModerateDegThre);
  nh->get_parameter("slopeSteepDegThre", slopeSteepDegThre);
  nh->get_parameter("useSlopeAsObstacle", useSlopeAsObstacle);
  nh->get_parameter("slopeObstacleDegThre", slopeObstacleDegThre);
  nh->get_parameter("loop_rate_hz", loopRateHz);
  loopRateHz = std::max(1.0, loopRateHz);

  resolvePlanarVoxelLattice(nh);

  auto subOdometry = nh->create_subscription<nav_msgs::msg::Odometry>(
      "lidar_odometry", 5, odometryHandler);

  auto subLaserCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      "registered_scan", 5, laserCloudHandler);

  auto subJoystick =
      nh->create_subscription<sensor_msgs::msg::Joy>("joy", 5, joystickHandler);

  auto subClearing = nh->create_subscription<std_msgs::msg::Float32>(
      "cloud_clearing", 5, clearingHandler);

  auto subTerrainCloudLocal =
      nh->create_subscription<sensor_msgs::msg::PointCloud2>(
          "terrain_map", 2, terrainCloudLocalHandler);

  auto pubTerrainCloud =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map_ext", 2);
  auto pubTraversabilityGrid =
      nh->create_publisher<nav_msgs::msg::OccupancyGrid>("traversability_grid", 2);
  auto pubTraversabilityHeightDiffGrid =
      nh->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "traversability_height_diff_grid", 2);
  auto pubTraversabilityOccupancyRatioGrid =
      nh->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "traversability_occupancy_ratio_grid", 2);
  auto pubTraversabilityGroundConfidenceGrid =
      nh->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "traversability_ground_confidence_grid", 2);
  auto pubTraversabilitySlopeGrid =
      nh->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "traversability_slope_grid", 2);
  auto pubTraversabilitySlopeBandGrid =
      nh->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "traversability_slope_band_grid", 2);

  for (int i = 0; i < kTerrainVoxelNum; i++) {
    terrainVoxelCloud[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }

  downSizeFilter.setLeafSize(scanVoxelSize, scanVoxelSize, scanVoxelSize);

  std::vector<int> pointIdxNKNSearch;
  std::vector<float> pointNKNSquaredDistance;

  rclcpp::Rate rate(loopRateHz);
  bool status = rclcpp::ok();
  while (status) {
    try {
      rclcpp::spin_some(nh);
    } catch (const rclcpp::exceptions::RCLError &) {
      // SIGINT may invalidate the context after the loop's status check.
      if (!rclcpp::ok()) {
        break;
      }
      throw;
    }

    if (newlaserCloud) {
      newlaserCloud = false;

      // terrain voxel roll over
      float terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      float terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;

      while (vehicleX - terrainVoxelCenX < -terrainVoxelSize) {
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) +
                                indY];
          for (int indX = terrainVoxelWidth - 1; indX >= 1; indX--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * (indX - 1) + indY];
          }
          terrainVoxelCloud[indY] = terrainVoxelCloudPtr;
          terrainVoxelCloud[indY]->clear();
        }
        terrainVoxelShiftX--;
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleX - terrainVoxelCenX > terrainVoxelSize) {
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[indY];
          for (int indX = 0; indX < terrainVoxelWidth - 1; indX++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * (indX + 1) + indY];
          }
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) +
                            indY] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY]
              ->clear();
        }
        terrainVoxelShiftX++;
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleY - terrainVoxelCenY < -terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * indX +
                                (terrainVoxelWidth - 1)];
          for (int indY = terrainVoxelWidth - 1; indY >= 1; indY--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * indX + (indY - 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX]->clear();
        }
        terrainVoxelShiftY--;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      while (vehicleY - terrainVoxelCenY > terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * indX];
          for (int indY = 0; indY < terrainVoxelWidth - 1; indY++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * indX + (indY + 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX +
                            (terrainVoxelWidth - 1)] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)]
              ->clear();
        }
        terrainVoxelShiftY++;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      // stack registered laser scans
      pcl::PointXYZI point;
      int laserCloudCropSize = laserCloudCrop->points.size();
      for (int i = 0; i < laserCloudCropSize; i++) {
        point = laserCloudCrop->points[i];

        int indX =
            static_cast<int>((point.x - vehicleX + terrainVoxelSize / 2) /
                             terrainVoxelSize) +
            terrainVoxelHalfWidth;
        int indY =
            static_cast<int>((point.y - vehicleY + terrainVoxelSize / 2) /
                             terrainVoxelSize) +
            terrainVoxelHalfWidth;

        if (point.x - vehicleX + terrainVoxelSize / 2 < 0)
          indX--;
        if (point.y - vehicleY + terrainVoxelSize / 2 < 0)
          indY--;

        if (indX >= 0 && indX < terrainVoxelWidth && indY >= 0 &&
            indY < terrainVoxelWidth) {
          terrainVoxelCloud[terrainVoxelWidth * indX + indY]->push_back(point);
          terrainVoxelUpdateNum[terrainVoxelWidth * indX + indY]++;
        }
      }

      for (int ind = 0; ind < kTerrainVoxelNum; ind++) {
        if (terrainVoxelUpdateNum[ind] >= voxelPointUpdateThre ||
            laserCloudTime - systemInitTime - terrainVoxelUpdateTime[ind] >=
                voxelTimeUpdateThre ||
            clearingCloud) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[ind];

          laserCloudDwz->clear();
          downSizeFilter.setInputCloud(terrainVoxelCloudPtr);
          downSizeFilter.filter(*laserCloudDwz);

          terrainVoxelCloudPtr->clear();
          int laserCloudDwzSize = laserCloudDwz->points.size();
          for (int i = 0; i < laserCloudDwzSize; i++) {
            point = laserCloudDwz->points[i];
            float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                             (point.y - vehicleY) * (point.y - vehicleY));
            if (point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
                point.z - vehicleZ < upperBoundZ + disRatioZ * dis &&
                (laserCloudTime - systemInitTime - point.intensity <
                     decayTime ||
                 dis < noDecayDis) &&
                !(dis < clearingDis && clearingCloud)) {
              terrainVoxelCloudPtr->push_back(point);
            }
          }

          terrainVoxelUpdateNum[ind] = 0;
          terrainVoxelUpdateTime[ind] = laserCloudTime - systemInitTime;
        }
      }

      terrainCloud->clear();
      for (int indX = terrainVoxelHalfWidth - 10;
           indX <= terrainVoxelHalfWidth + 10; indX++) {
        for (int indY = terrainVoxelHalfWidth - 10;
             indY <= terrainVoxelHalfWidth + 10; indY++) {
          *terrainCloud += *terrainVoxelCloud[terrainVoxelWidth * indX + indY];
        }
      }

      // Snap the lattice phase before any point is binned, so binning and the
      // published origin agree within this cycle.
      updatePlanarAnchor();

      // Reset all per-cell semantic statistics, then rebuild them from the
      // latest aggregated terrain cloud.
      for (int i = 0; i < planarVoxelNum; i++) {
        planarVoxelElev[i] = 0;
        planarVoxelConn[i] = 0;
        planarVoxelMaxRelHeight[i] = 0.0f;
        planarVoxelMinZ[i] = std::numeric_limits<float>::infinity();
        planarVoxelMaxZ[i] = -std::numeric_limits<float>::infinity();
        planarVoxelHeightDiff[i] = 0.0f;
        planarVoxelOccupancyRatio[i] = 0.0f;
        planarVoxelGroundConfidence[i] = 0.0f;
        planarVoxelSlopeDeg[i] = 0.0f;
        planarVoxelSlopeBand[i] = 0.0f;
        planarVoxelPointCount[i] = 0;
        planarPointElev[i].clear();
        planarCenterPointElev[i].clear();
        planarOverheadSlabSum[i] = 0.0;
        planarOverheadSlabCount[i] = 0;
        planarSubOverheadMinZ[i] = std::numeric_limits<float>::infinity();
        planarSubOverheadMaxZ[i] = -std::numeric_limits<float>::infinity();
        planarSubOverheadCount[i] = 0;
      }

      int terrainCloudSize = terrainCloud->points.size();
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];
        float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                         (point.y - vehicleY) * (point.y - vehicleY));
        if (point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
            point.z - vehicleZ < upperBoundZ + disRatioZ * dis) {
          int indX = terrain_analysis_ext::planarVoxelIndex1D(
              point.x, planarAnchorX, planarVoxelSize, planarVoxelHalfWidth);
          int indY = terrain_analysis_ext::planarVoxelIndex1D(
              point.y, planarAnchorY, planarVoxelSize, planarVoxelHalfWidth);

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            planarCenterPointElev[planarVoxelWidth * indX + indY].push_back(
                point.z);
          }
          for (int dX = -1; dX <= 1; dX++) {
            for (int dY = -1; dY <= 1; dY++) {
              if (indX + dX >= 0 && indX + dX < planarVoxelWidth &&
                  indY + dY >= 0 && indY + dY < planarVoxelWidth) {
                planarPointElev[planarVoxelWidth * (indX + dX) + indY + dY]
                    .push_back(point.z);
              }
            }
          }
        }
      }

      // Estimate ground elevation by a low quantile within the non-overhead band
      // so dense overhead beam faces and adjacent sidewalls do not drag ground up.
      if (useSorting) {
        for (int i = 0; i < planarVoxelNum; i++) {
          if (!planarPointElev[i].empty()) {
            sort(planarPointElev[i].begin(), planarPointElev[i].end());
            float ground_elev = terrain_analysis_ext::groundBandQuantile(
                planarPointElev[i], quantileZ, traversabilityOverheadHeight);
            if (planarCenterPointElev[i].size() >= 2U) {
              sort(planarCenterPointElev[i].begin(),
                   planarCenterPointElev[i].end());
              const float center_elev =
                  terrain_analysis_ext::groundBandQuantile(
                      planarCenterPointElev[i], quantileZ,
                      traversabilityOverheadHeight);
              ground_elev = std::min(ground_elev, center_elev);
            }
            planarVoxelElev[i] = ground_elev;
          }
        }
      } else {
        for (int i = 0; i < planarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          if (planarPointElevSize > 0) {
            float minZ = 1000.0;
            int minID = -1;
            for (int j = 0; j < planarPointElevSize; j++) {
              if (planarPointElev[i][j] < minZ) {
                minZ = planarPointElev[i][j];
                minID = j;
              }
            }

            if (minID != -1) {
              planarVoxelElev[i] = planarPointElev[i][minID];
            }
          }
        }
      }

      // Revisit raw points and accumulate per-cell vertical extent statistics.
      // Points in (overhead - 0.03, overhead) are deferred until the local underside
      // slab mean is evaluated so -1sigma noise on a passable overhead beam does not
      // trigger false hard obstacles while low beams and 20 mm protrusions stay blocked.
      const bool use_slab_overhead =
          traversabilityOverheadHeight > 0.04 &&
          std::isfinite(traversabilityOverheadHeight);
      const double body_max_rel = traversabilityOverheadHeight - 0.030;
      if (use_slab_overhead) {
        // Floating tunnel-lintel front faces without floor points in their 3x3 window self-anchor
        // planarVoxelElev to the lintel underside, turning its vertical thickness into a false
        // 51..63% obstacle stripe. Propagate adjacent non-obstacle floor strictly into cells whose
        // lowest return clears neighbor_floor + body_max_rel (zero <=0.219 m body hits); the
        // underside slab test below still enforces the strict traversabilityOverheadHeight gate.
        std::vector<float> min_cz(planarVoxelNum, std::numeric_limits<float>::infinity());
        std::vector<uint8_t> has_body(planarVoxelNum, 0U);
        for (int i = 0; i < planarVoxelNum; ++i) {
          for (float pz : planarCenterPointElev[i]) {
            min_cz[i] = std::min(min_cz[i], pz);
            const double rel = static_cast<double>(pz) - static_cast<double>(planarVoxelElev[i]);
            if (rel >= traversabilitySafeHeightThre && rel <= body_max_rel) {
              has_body[i] = 1U;
            }
          }
        }
        for (int pass = 0; pass < 3; ++pass) {
          std::vector<float> next_elev = planarVoxelElev;
          bool changed = false;
          for (int ix = 0; ix < planarVoxelWidth; ++ix) {
            for (int iy = 0; iy < planarVoxelWidth; ++iy) {
              const int ind = planarVoxelWidth * ix + iy;
              if (!std::isfinite(min_cz[ind])) {continue;}
              float best = planarVoxelElev[ind];
              for (int dx = -1; dx <= 1; ++dx) {
                const int nx = ix + dx;
                if (nx < 0 || nx >= planarVoxelWidth) {continue;}
                for (int dy = -1; dy <= 1; ++dy) {
                  if (dx == 0 && dy == 0) {continue;}
                  const int ny = iy + dy;
                  if (ny < 0 || ny >= planarVoxelWidth) {continue;}
                  const int nb = planarVoxelWidth * nx + ny;
                  if (planarPointElev[nb].empty() || has_body[nb]) {continue;}
                  if (static_cast<double>(min_cz[ind]) - static_cast<double>(planarVoxelElev[nb]) >
                          body_max_rel && planarVoxelElev[nb] < best) {
                    best = planarVoxelElev[nb];
                  }
                }
              }
              if (best < planarVoxelElev[ind] - 1e-4f) {
                next_elev[ind] = best;
                has_body[ind] = 0U;
                changed = true;
              }
            }
          }
          planarVoxelElev.swap(next_elev);
          if (!changed) {break;}
        }
      }
      const double slab_top_rel = traversabilityOverheadHeight + 0.045;
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];
        float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                         (point.y - vehicleY) * (point.y - vehicleY));
        if (point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
            point.z - vehicleZ < upperBoundZ + disRatioZ * dis) {
          int indX = terrain_analysis_ext::planarVoxelIndex1D(
              point.x, planarAnchorX, planarVoxelSize, planarVoxelHalfWidth);
          int indY = terrain_analysis_ext::planarVoxelIndex1D(
              point.y, planarAnchorY, planarVoxelSize, planarVoxelHalfWidth);

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            const int ind = planarVoxelWidth * indX + indY;
            if (!use_slab_overhead) {
              terrain_analysis_ext::accumulateVoxelPoint(
                  point.z, planarVoxelElev[ind], traversabilityOverheadHeight,
                  planarVoxelMaxRelHeight[ind], planarVoxelMinZ[ind],
                  planarVoxelMaxZ[ind], planarVoxelPointCount[ind]);
            } else {
              const double rel =
                  static_cast<double>(point.z) -
                  static_cast<double>(planarVoxelElev[ind]);
              if (rel <= body_max_rel) {
                terrain_analysis_ext::accumulateVoxelPoint(
                    point.z, planarVoxelElev[ind], 0.0,
                    planarVoxelMaxRelHeight[ind], planarVoxelMinZ[ind],
                    planarVoxelMaxZ[ind], planarVoxelPointCount[ind]);
              } else {
                if (rel <= slab_top_rel) {
                  planarOverheadSlabSum[ind] += rel;
                  ++planarOverheadSlabCount[ind];
                }
                if (!terrain_analysis_ext::isOverheadPoint(
                        point.z, planarVoxelElev[ind],
                        traversabilityOverheadHeight)) {
                  planarSubOverheadMinZ[ind] =
                      std::min(planarSubOverheadMinZ[ind], point.z);
                  planarSubOverheadMaxZ[ind] =
                      std::max(planarSubOverheadMaxZ[ind], point.z);
                  ++planarSubOverheadCount[ind];
                }
              }
            }
          }
        }
      }
      if (use_slab_overhead) {
        // Scale underside-slab averaging radius to physical meters (~0.15 m) so 5 cm voxels
        // under a passable >=0.249 m beam front face still gather enough underside samples
        // without lowering the 0.249 m headroom gate or affecting <=0.219 m body obstacles.
        const int slab_rad = std::max(
            1, std::min(3, static_cast<int>(
                std::lround(0.15 / std::max(1e-3, static_cast<double>(planarVoxelSize))))));
        for (int indX = 0; indX < planarVoxelWidth; ++indX) {
          for (int indY = 0; indY < planarVoxelWidth; ++indY) {
            const int ind = planarVoxelWidth * indX + indY;
            if (planarSubOverheadCount[ind] <= 0) {
              continue;
            }
            const int own_cnt = planarOverheadSlabCount[ind];
            const double own_mean =
                own_cnt > 0 ? (planarOverheadSlabSum[ind] / own_cnt) : 0.0;
            bool clears_overhead = false;
            if (!(own_cnt >= 4 &&
                  own_mean < traversabilityOverheadHeight - 0.012)) {
              double sum = planarOverheadSlabSum[ind];
              int cnt = own_cnt;
              for (int dx = -slab_rad; dx <= slab_rad; ++dx) {
                const int nx = indX + dx;
                if (nx < 0 || nx >= planarVoxelWidth) {continue;}
                for (int dy = -slab_rad; dy <= slab_rad; ++dy) {
                  if (dx == 0 && dy == 0) {continue;}
                  const int ny = indY + dy;
                  if (ny < 0 || ny >= planarVoxelWidth) {continue;}
                  const int nb = planarVoxelWidth * nx + ny;
                  // Skip adjacent vertical walls or elevated steps so sidewall returns in
                  // (body_max_rel, overhead) do not poison a tunnel floor cell's underside slab.
                  if (planarVoxelMaxRelHeight[nb] >= traversabilitySafeHeightThre ||
                      std::fabs(planarVoxelElev[nb] - planarVoxelElev[ind]) > 0.045f) {
                    continue;
                  }
                  sum += planarOverheadSlabSum[nb];
                  cnt += planarOverheadSlabCount[nb];
                }
              }
              clears_overhead =
                  cnt >= 2 && (sum / cnt) >= traversabilityOverheadHeight;
            }
            if (!clears_overhead) {
              const float rel = planarSubOverheadMaxZ[ind] - planarVoxelElev[ind];
              if (rel >= 0.0f) {
                planarVoxelMaxRelHeight[ind] =
                    std::max(planarVoxelMaxRelHeight[ind], rel);
              }
              planarVoxelMinZ[ind] =
                  std::min(planarVoxelMinZ[ind], planarSubOverheadMinZ[ind]);
              planarVoxelMaxZ[ind] =
                  std::max(planarVoxelMaxZ[ind], planarSubOverheadMaxZ[ind]);
              planarVoxelPointCount[ind] += planarSubOverheadCount[ind];
            }
          }
        }
      }

      // Convert raw point count and vertical spread into a simple occupancy
      // ratio. This is still a 2D cost input, not a full 3D occupancy model.
      for (int i = 0; i < planarVoxelNum; ++i) {
        if (planarVoxelPointCount[i] <= 0 ||
            !std::isfinite(planarVoxelMinZ[i]) ||
            !std::isfinite(planarVoxelMaxZ[i])) {
          continue;
        }

        planarVoxelHeightDiff[i] = terrain_analysis_ext::voxelHeightDiff(
            planarVoxelMinZ[i], planarVoxelMaxZ[i]);
        const double height_metric = static_cast<double>(
            terrain_analysis_ext::voxelHeightMetric(
                planarVoxelMinZ[i], planarVoxelMaxZ[i], planarVoxelMaxRelHeight[i]));
        if (height_metric <= 0.5 * traversabilitySafeHeightThre) {
          planarVoxelOccupancyRatio[i] = 0.0f;
          continue;
        }

        const double vertical_span =
            std::max(height_metric, static_cast<double>(scanVoxelSize));
        const double occupancy_ratio = clampUnit(
            ((static_cast<double>(planarVoxelPointCount[i]) + 1.0) *
             static_cast<double>(scanVoxelSize)) /
            vertical_span);
        planarVoxelOccupancyRatio[i] = static_cast<float>(occupancy_ratio);
      }

      // Optional connectivity flood-fill to reject disconnected ceiling-like
      // surfaces and preserve only terrain connected to the robot vicinity.
      if (checkTerrainConn) {
        int ind =
            planarVoxelWidth * planarVoxelHalfWidth + planarVoxelHalfWidth;
        if (planarPointElev[ind].size() == 0)
          planarVoxelElev[ind] = vehicleZ + terrainUnderVehicle;

        planarVoxelQueue.push(ind);
        planarVoxelConn[ind] = 1;
        while (!planarVoxelQueue.empty()) {
          int front = planarVoxelQueue.front();
          planarVoxelConn[front] = 2;
          planarVoxelQueue.pop();

          int indX = static_cast<int>(front / planarVoxelWidth);
          int indY = front % planarVoxelWidth;
          for (int dX = -10; dX <= 10; dX++) {
            for (int dY = -10; dY <= 10; dY++) {
              if (indX + dX >= 0 && indX + dX < planarVoxelWidth &&
                  indY + dY >= 0 && indY + dY < planarVoxelWidth) {
                ind = planarVoxelWidth * (indX + dX) + indY + dY;
                if (planarVoxelConn[ind] == 0 &&
                    planarPointElev[ind].size() > 0) {
                  if (fabs(planarVoxelElev[front] - planarVoxelElev[ind]) <
                      terrainConnThre) {
                    planarVoxelQueue.push(ind);
                    planarVoxelConn[ind] = 1;
                  } else if (fabs(planarVoxelElev[front] -
                                  planarVoxelElev[ind]) >
                             ceilingFilteringThre) {
                    planarVoxelConn[ind] = -1;
                  }
                }
              }
            }
          }
        }
      }

      // Compute slope only after ground elevation and connectivity have been
      // stabilized, so invalid neighbors do not contaminate the gradient.
      computeSlopeGrid();

      const bool need_terrain_cloud =
          pubTerrainCloud && pubTerrainCloud->get_subscription_count() > 0U;
      if (need_terrain_cloud) {
        // compute terrain map beyond localTerrainMapRadius
        terrainCloudElev->clear();
        int terrainCloudElevSize = 0;
        for (int i = 0; i < terrainCloudSize; i++) {
          point = terrainCloud->points[i];
          float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                           (point.y - vehicleY) * (point.y - vehicleY));
          if (point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
              point.z - vehicleZ < upperBoundZ + disRatioZ * dis &&
              dis > localTerrainMapRadius) {
            int indX = terrain_analysis_ext::planarVoxelIndex1D(
                point.x, planarAnchorX, planarVoxelSize, planarVoxelHalfWidth);
            int indY = terrain_analysis_ext::planarVoxelIndex1D(
                point.y, planarAnchorY, planarVoxelSize, planarVoxelHalfWidth);

            if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
                indY < planarVoxelWidth) {
              int ind = planarVoxelWidth * indX + indY;
              float disZ = fabs(point.z - planarVoxelElev[ind]);
              if (disZ < vehicleHeight &&
                  (planarVoxelConn[ind] == 2 || !checkTerrainConn)) {
                terrainCloudElev->push_back(point);
                terrainCloudElev->points[terrainCloudElevSize].x = point.x;
                terrainCloudElev->points[terrainCloudElevSize].y = point.y;
                terrainCloudElev->points[terrainCloudElevSize].z = point.z;
                terrainCloudElev->points[terrainCloudElevSize].intensity = disZ;

                terrainCloudElevSize++;
              }
            }
          }
        }

        // merge in local terrain map within localTerrainMapRadius
        int terrainCloudLocalSize = terrainCloudLocal->points.size();
        for (int i = 0; i < terrainCloudLocalSize; i++) {
          point = terrainCloudLocal->points[i];
          float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                           (point.y - vehicleY) * (point.y - vehicleY));
          if (dis <= localTerrainMapRadius) {
            terrainCloudElev->push_back(point);
          }
        }
      }

      clearingCloud = false;

      const auto publish_stamp = nh->get_clock()->now();
      if (need_terrain_cloud) {
        // publish points with elevation
        sensor_msgs::msg::PointCloud2 terrainCloud2;
        pcl::toROSMsg(*terrainCloudElev, terrainCloud2);
        terrainCloud2.header.stamp = publish_stamp;
        terrainCloud2.header.frame_id = "odom";
        pubTerrainCloud->publish(terrainCloud2);
      }
      publishTraversabilityGrid(pubTraversabilityGrid,
                                pubTraversabilityHeightDiffGrid,
                                pubTraversabilityOccupancyRatioGrid,
                                pubTraversabilityGroundConfidenceGrid,
                                pubTraversabilitySlopeGrid,
                                pubTraversabilitySlopeBandGrid,
                                publish_stamp);
    }

    status = rclcpp::ok();
    rate.sleep();
  }

  return 0;
}
