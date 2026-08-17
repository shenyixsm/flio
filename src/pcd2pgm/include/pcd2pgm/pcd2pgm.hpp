// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PCD2PGM__PCD2PGM_HPP_
#define PCD2PGM__PCD2PGM_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pcl/filters/passthrough.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace pcd2pgm
{
class Pcd2PgmNode : public rclcpp::Node
{
public:
  explicit Pcd2PgmNode(const rclcpp::NodeOptions & options);

private:
  void declareParameters();

  void getParameters();

  bool loadPointCloud();

  void passThroughFilter(double thre_low, double thre_high, bool flag_in);

  void radiusOutlierFilter(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & pcd_cloud0, double radius, int thre_count);

  void setMapTopicMsg(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, nav_msgs::msg::OccupancyGrid & msg);

  void setTerrainMapTopicMsg(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, nav_msgs::msg::OccupancyGrid & msg);

  pcl::PointCloud<pcl::PointXYZ>::Ptr filterAnalysisCloud();

  static float computePercentile(std::vector<float> & values, float percentile);

  float estimateGroundZ(std::vector<float> & values) const;

  static int clampOccupancy(int value);

  int computeTerrainOccupancy(
    float obstacle_height, float obstacle_ratio, float obstacle_candidate_ratio,
    float height_diff, float slope) const;

  void publishCallback();

  void applyTransform();

  float thre_z_min_;
  float thre_z_max_;
  float thre_radius_;
  bool flag_pass_through_;
  bool terrain_mode_;
  std::string z_filter_mode_;
  float map_resolution_;
  int thres_point_count_;
  float max_step_height_;
  float robot_body_height_;
  float analysis_z_min_;
  float analysis_z_max_;
  float ground_percentile_;
  std::string ground_estimation_method_;
  float ground_cluster_tolerance_;
  float ground_cluster_percentile_;
  float ground_layer_max_gap_;
  float ground_layer_count_ratio_;
  float obstacle_percentile_;
  float flat_step_threshold_;
  int step_cost_max_;
  int min_points_per_cell_;
  float obstacle_min_height_;
  float obstacle_ratio_threshold_;
  float low_obstacle_lethal_height_;
  float max_slope_traversable_;
  float slope_cost_start_;
  float height_cost_start_;
  float slope_cost_scale_;
  float height_cost_scale_;
  bool slope_compensation_enabled_;
  int slope_fit_radius_;
  int min_slope_fit_neighbors_;
  bool allow_low_step_slope_bypass_;
  float low_step_slope_bypass_height_;
  std::string hole_fill_mode_;
  int hole_fill_radius_;
  int hole_fill_min_neighbors_;
  int hole_fill_cost_;
  int interp_search_radius_;
  int min_interp_neighbors_;
  int obstacle_inflation_radius_;
  std::string input_file_;
  std::string map_topic_name_;
  std::vector<double> odom_to_lidar_odom_;

  std::shared_ptr<pcl::PointCloud<pcl::PointXYZ>> pcd_cloud_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_after_pass_through_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_after_radius_;
  nav_msgs::msg::OccupancyGrid map_topic_msg_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace pcd2pgm

#endif  // PCD2PGM__PCD2PGM_HPP_
