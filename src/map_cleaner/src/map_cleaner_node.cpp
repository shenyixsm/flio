#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <vector>

#include <pcl/features/normal_3d.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

// FAST-LIO usually writes PointXYZINormal maps. The cleaner also accepts
// older PointXYZI files; normals are recomputed before the output is saved.
using PointType = pcl::PointXYZINormal;
using PointCloud = pcl::PointCloud<PointType>;

struct VoxelKey
{
    std::int64_t x{};
    std::int64_t y{};
    std::int64_t z{};

    bool operator==(const VoxelKey& other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelKeyHash
{
    std::size_t operator()(const VoxelKey& key) const
    {
        std::size_t seed = std::hash<std::int64_t>{}(key.x);
        seed ^= std::hash<std::int64_t>{}(key.y) + 0x9e3779b97f4a7c15ULL +
            (seed << 6U) + (seed >> 2U);
        seed ^= std::hash<std::int64_t>{}(key.z) + 0x9e3779b97f4a7c15ULL +
            (seed << 6U) + (seed >> 2U);
        return seed;
    }
};

struct CleanerConfig
{
    double voxel_size{0.05};
    bool voxel_filter_enabled{false};

    int normal_k{30};
    bool structural_protection_enabled{true};
    double horizontal_normal_z_min{0.70};
    double planar_curvature_max{0.015};

    bool radius_filter_enabled{true};
    double radius_search{0.20};
    int radius_min_neighbors{3};
    int sor_mean_k{30};
    double sor_stddev{1.0};

    bool human_cluster_filter_enabled{true};
    double human_cluster_voxel_size{0.10};
    double human_cluster_tolerance{0.15};
    int human_cluster_min_points{12};
    double human_min_height{0.45};
    double human_max_height{2.60};
    double human_min_width{0.18};
    double human_max_width{1.40};
    double human_min_vertical_ratio{1.15};
    double human_structure_support_radius{0.12};
    double human_structure_support_ratio{0.25};
};

VoxelKey voxelKey(const PointType& point, double voxel_size)
{
    return {
        static_cast<std::int64_t>(std::floor(static_cast<double>(point.x) / voxel_size)),
        static_cast<std::int64_t>(std::floor(static_cast<double>(point.y) / voxel_size)),
        static_cast<std::int64_t>(std::floor(static_cast<double>(point.z) / voxel_size))};
}

class MapCleanerNode : public rclcpp::Node
{
public:
    MapCleanerNode() : Node("map_cleaner_node")
    {
        declare_parameter<std::string>("input_pcd", "");
        declare_parameter<std::string>("output_pcd", "");
        declare_parameter<double>("voxel_size", 0.05);
        declare_parameter<bool>("voxel_filter_enabled", false);
        declare_parameter<int>("normal_k", 30);

        declare_parameter<bool>("structural_protection_enabled", true);
        declare_parameter<double>("horizontal_normal_z_min", 0.70);
        declare_parameter<double>("planar_curvature_max", 0.015);

        declare_parameter<bool>("radius_filter_enabled", true);
        declare_parameter<double>("radius_search", 0.20);
        declare_parameter<int>("radius_min_neighbors", 3);
        declare_parameter<int>("sor_mean_k", 30);
        declare_parameter<double>("sor_stddev", 1.0);

        declare_parameter<bool>("human_cluster_filter_enabled", true);
        declare_parameter<double>("human_cluster_voxel_size", 0.10);
        declare_parameter<double>("human_cluster_tolerance", 0.15);
        declare_parameter<int>("human_cluster_min_points", 12);
        declare_parameter<double>("human_min_height", 0.45);
        declare_parameter<double>("human_max_height", 2.60);
        declare_parameter<double>("human_min_width", 0.18);
        declare_parameter<double>("human_max_width", 1.40);
        declare_parameter<double>("human_min_vertical_ratio", 1.15);
        declare_parameter<double>("human_structure_support_radius", 0.12);
        declare_parameter<double>("human_structure_support_ratio", 0.25);

        CleanerConfig config;
        config.voxel_size = std::max(0.01, get_parameter("voxel_size").as_double());
        config.voxel_filter_enabled = get_parameter("voxel_filter_enabled").as_bool();
        config.normal_k = std::max(5, static_cast<int>(get_parameter("normal_k").as_int()));
        config.structural_protection_enabled =
            get_parameter("structural_protection_enabled").as_bool();
        config.horizontal_normal_z_min = std::clamp(
            get_parameter("horizontal_normal_z_min").as_double(), 0.0, 1.0);
        config.planar_curvature_max = std::max(
            0.001, get_parameter("planar_curvature_max").as_double());

        config.radius_filter_enabled = get_parameter("radius_filter_enabled").as_bool();
        config.radius_search = std::max(
            config.voxel_size, get_parameter("radius_search").as_double());
        config.radius_min_neighbors = std::max(
            1, static_cast<int>(get_parameter("radius_min_neighbors").as_int()));
        config.sor_mean_k = std::max(
            3, static_cast<int>(get_parameter("sor_mean_k").as_int()));
        config.sor_stddev = std::max(0.1, get_parameter("sor_stddev").as_double());

        config.human_cluster_filter_enabled =
            get_parameter("human_cluster_filter_enabled").as_bool();
        config.human_cluster_voxel_size = std::max(
            config.voxel_size, get_parameter("human_cluster_voxel_size").as_double());
        config.human_cluster_tolerance = std::max(
            config.human_cluster_voxel_size,
            get_parameter("human_cluster_tolerance").as_double());
        config.human_cluster_min_points = std::max(
            4, static_cast<int>(get_parameter("human_cluster_min_points").as_int()));
        config.human_min_height = std::max(
            0.1, get_parameter("human_min_height").as_double());
        config.human_max_height = std::max(
            config.human_min_height, get_parameter("human_max_height").as_double());
        config.human_min_width = std::max(
            0.05, get_parameter("human_min_width").as_double());
        config.human_max_width = std::max(
            config.human_min_width, get_parameter("human_max_width").as_double());
        config.human_min_vertical_ratio = std::max(
            1.0, get_parameter("human_min_vertical_ratio").as_double());
        config.human_structure_support_radius = std::max(
            0.02, get_parameter("human_structure_support_radius").as_double());
        config.human_structure_support_ratio = std::clamp(
            get_parameter("human_structure_support_ratio").as_double(), 0.0, 1.0);

        const std::string input_file = get_parameter("input_pcd").as_string();
        const std::string output_file = get_parameter("output_pcd").as_string();

        RCLCPP_INFO(get_logger(), "开始地图清洗：保护结构面并剔除人体形状动态簇");
        RCLCPP_INFO(get_logger(), "输入文件: %s", input_file.c_str());
        RCLCPP_INFO(get_logger(), "输出文件: %s", output_file.c_str());
        RCLCPP_INFO(
            get_logger(),
            "参数: structural=%s(curvature<=%.3f, |normal_z|>=%.2f), "
            "human_cluster=%s(voxel=%.2f, tolerance=%.2f, support<%.0f%%)",
            config.structural_protection_enabled ? "on" : "off",
            config.planar_curvature_max, config.horizontal_normal_z_min,
            config.human_cluster_filter_enabled ? "on" : "off",
            config.human_cluster_voxel_size, config.human_cluster_tolerance,
            config.human_structure_support_ratio * 100.0);

        success_ = processMap(input_file, output_file, config);
    }

    bool success() const
    {
        return success_;
    }

private:
    static void copyCloudMetadata(const PointCloud& input, PointCloud& output)
    {
        output.header = input.header;
        output.sensor_origin_ = input.sensor_origin_;
        output.sensor_orientation_ = input.sensor_orientation_;
    }

    static double removalPercent(std::size_t before, std::size_t after)
    {
        return before == 0 ? 0.0 : 100.0 * static_cast<double>(before - after) /
            static_cast<double>(before);
    }

    bool ensureCloud(const PointCloud::Ptr& cloud, const char* stage)
    {
        if (cloud == nullptr || cloud->empty()) {
            RCLCPP_ERROR(get_logger(), "%s后点云为空。", stage);
            return false;
        }
        return true;
    }

    PointCloud::Ptr sanitizeCloud(const PointCloud::Ptr& input)
    {
        PointCloud::Ptr output(new PointCloud);
        copyCloudMetadata(*input, *output);
        output->points.reserve(input->size());

        for (const auto& point : input->points) {
            if (std::isfinite(point.x) && std::isfinite(point.y) &&
                std::isfinite(point.z)) {
                output->points.push_back(point);
            }
        }
        output->width = static_cast<std::uint32_t>(output->size());
        output->height = 1;
        output->is_dense = true;
        return output;
    }

    PointCloud::Ptr voxelFilter(const PointCloud::Ptr& input, double leaf_size)
    {
        PointCloud::Ptr output(new PointCloud);
        copyCloudMetadata(*input, *output);

        pcl::VoxelGrid<PointType> filter;
        filter.setInputCloud(input);
        filter.setLeafSize(
            static_cast<float>(leaf_size), static_cast<float>(leaf_size),
            static_cast<float>(leaf_size));
        filter.filter(*output);
        copyCloudMetadata(*input, *output);
        return output;
    }

    bool estimateNormals(const PointCloud::Ptr& cloud, int normal_k, const char* stage)
    {
        if (!ensureCloud(cloud, stage)) {
            return false;
        }

        pcl::NormalEstimation<PointType, pcl::Normal> estimator;
        pcl::search::KdTree<PointType>::Ptr tree(new pcl::search::KdTree<PointType>);
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
        estimator.setInputCloud(cloud);
        estimator.setSearchMethod(tree);
        estimator.setKSearch(std::max(5, normal_k));
        estimator.compute(*normals);

        PointCloud::Ptr valid(new PointCloud);
        copyCloudMetadata(*cloud, *valid);
        valid->points.reserve(cloud->size());
        std::size_t invalid = 0;

        for (std::size_t i = 0; i < cloud->size() && i < normals->size(); ++i) {
            const auto& normal = normals->points[i];
            const float nx = normal.normal_x;
            const float ny = normal.normal_y;
            const float nz = normal.normal_z;
            const float length = std::sqrt(nx * nx + ny * ny + nz * nz);

            if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz) ||
                !std::isfinite(length) || length < 1e-6f) {
                ++invalid;
                continue;
            }

            PointType point = cloud->points[i];
            point.normal_x = nx / length;
            point.normal_y = ny / length;
            point.normal_z = nz / length;
            point.curvature = std::isfinite(normal.curvature) ? normal.curvature : 0.0f;
            valid->points.push_back(point);
        }

        valid->width = static_cast<std::uint32_t>(valid->size());
        valid->height = 1;
        valid->is_dense = true;
        cloud->swap(*valid);

        RCLCPP_INFO(
            get_logger(), "%s法向量完成: 有效=%zu, 无效=%zu, k=%d",
            stage, cloud->size(), invalid, std::max(5, normal_k));
        return ensureCloud(cloud, stage);
    }

    std::pair<PointCloud::Ptr, PointCloud::Ptr> splitStructural(
        const PointCloud::Ptr& input, const CleanerConfig& config)
    {
        PointCloud::Ptr structural(new PointCloud);
        PointCloud::Ptr candidates(new PointCloud);
        copyCloudMetadata(*input, *structural);
        copyCloudMetadata(*input, *candidates);
        structural->points.reserve(input->size());
        candidates->points.reserve(input->size());

        for (const auto& point : input->points) {
            const bool horizontal = std::abs(point.normal_z) >=
                static_cast<float>(config.horizontal_normal_z_min);
            const bool planar = std::isfinite(point.curvature) &&
                point.curvature <= static_cast<float>(config.planar_curvature_max);

            if (config.structural_protection_enabled && (horizontal || planar)) {
                structural->points.push_back(point);
            } else {
                candidates->points.push_back(point);
            }
        }

        for (const auto& cloud : {structural, candidates}) {
            cloud->width = static_cast<std::uint32_t>(cloud->size());
            cloud->height = 1;
            cloud->is_dense = true;
        }

        RCLCPP_INFO(
            get_logger(), "结构面保护: %zu点，动态候选: %zu点",
            structural->size(), candidates->size());
        return {structural, candidates};
    }

    PointCloud::Ptr radiusFilter(
        const PointCloud::Ptr& input, const CleanerConfig& config)
    {
        PointCloud::Ptr output(new PointCloud);
        copyCloudMetadata(*input, *output);
        pcl::RadiusOutlierRemoval<PointType> filter;
        filter.setInputCloud(input);
        filter.setRadiusSearch(config.radius_search);
        filter.setMinNeighborsInRadius(config.radius_min_neighbors);
        filter.filter(*output);
        copyCloudMetadata(*input, *output);
        RCLCPP_INFO(
            get_logger(), "候选半径滤波: %zu -> %zu (剔除 %.2f%%)",
            input->size(), output->size(), removalPercent(input->size(), output->size()));
        return output;
    }

    PointCloud::Ptr statisticalFilter(
        const PointCloud::Ptr& input, const CleanerConfig& config)
    {
        if (input->size() < 4) {
            return input;
        }

        PointCloud::Ptr output(new PointCloud);
        copyCloudMetadata(*input, *output);
        pcl::StatisticalOutlierRemoval<PointType> filter;
        filter.setInputCloud(input);
        filter.setMeanK(std::min<int>(config.sor_mean_k, input->size() - 1));
        filter.setStddevMulThresh(config.sor_stddev);
        filter.filter(*output);
        copyCloudMetadata(*input, *output);
        RCLCPP_INFO(
            get_logger(), "候选 SOR: %zu -> %zu (剔除 %.2f%%)",
            input->size(), output->size(), removalPercent(input->size(), output->size()));
        return output;
    }

    bool hasStructuralSupport(
        const PointCloud::Ptr& sampled_cluster,
        const pcl::PointIndices& cluster,
        const pcl::search::KdTree<PointType>::Ptr& structural_tree,
        const CleanerConfig& config) const
    {
        if (structural_tree == nullptr || structural_tree->getInputCloud() == nullptr ||
            structural_tree->getInputCloud()->empty()) {
            return false;
        }

        std::vector<int> neighbours;
        std::vector<float> distances;
        int supported = 0;
        for (const int index : cluster.indices) {
            neighbours.clear();
            distances.clear();
            if (structural_tree->radiusSearch(
                    sampled_cluster->points[static_cast<std::size_t>(index)],
                    config.human_structure_support_radius, neighbours, distances) > 0) {
                ++supported;
            }
        }

        const double ratio = cluster.indices.empty() ? 1.0 :
            static_cast<double>(supported) / static_cast<double>(cluster.indices.size());
        return ratio >= config.human_structure_support_ratio;
    }

    PointCloud::Ptr removeHumanLikeClusters(
        const PointCloud::Ptr& input,
        const PointCloud::Ptr& structural,
        const CleanerConfig& config)
    {
        if (!config.human_cluster_filter_enabled ||
            input->size() < static_cast<std::size_t>(config.human_cluster_min_points)) {
            return input;
        }

        // Cluster on a sparse 10 cm representation to keep a large map tractable.
        // Removal is then applied to every original point in the corresponding
        // voxel, so this does not introduce a second map-wide downsampling pass.
        PointCloud::Ptr sampled = voxelFilter(input, config.human_cluster_voxel_size);
        if (sampled->size() < static_cast<std::size_t>(config.human_cluster_min_points)) {
            return input;
        }

        pcl::search::KdTree<PointType>::Ptr cluster_tree(new pcl::search::KdTree<PointType>);
        cluster_tree->setInputCloud(sampled);
        pcl::EuclideanClusterExtraction<PointType> extraction;
        extraction.setClusterTolerance(config.human_cluster_tolerance);
        extraction.setMinClusterSize(config.human_cluster_min_points);
        extraction.setMaxClusterSize(std::numeric_limits<int>::max());
        extraction.setSearchMethod(cluster_tree);
        extraction.setInputCloud(sampled);

        std::vector<pcl::PointIndices> clusters;
        extraction.extract(clusters);

        pcl::search::KdTree<PointType>::Ptr structural_tree;
        if (structural != nullptr && !structural->empty()) {
            structural_tree.reset(new pcl::search::KdTree<PointType>);
            structural_tree->setInputCloud(structural);
        }

        std::unordered_set<VoxelKey, VoxelKeyHash> remove_voxels;
        std::size_t human_clusters = 0;
        for (const auto& cluster : clusters) {
            if (cluster.indices.empty()) {
                continue;
            }

            Eigen::Vector3f minimum(
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max());
            Eigen::Vector3f maximum(
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest());
            for (const int index : cluster.indices) {
                const auto& point = sampled->points[static_cast<std::size_t>(index)];
                minimum.x() = std::min(minimum.x(), point.x);
                minimum.y() = std::min(minimum.y(), point.y);
                minimum.z() = std::min(minimum.z(), point.z);
                maximum.x() = std::max(maximum.x(), point.x);
                maximum.y() = std::max(maximum.y(), point.y);
                maximum.z() = std::max(maximum.z(), point.z);
            }

            const double height = maximum.z() - minimum.z();
            const double width = std::max(
                static_cast<double>(maximum.x() - minimum.x()),
                static_cast<double>(maximum.y() - minimum.y()));
            const bool human_shape =
                height >= config.human_min_height &&
                height <= config.human_max_height &&
                width >= config.human_min_width &&
                width <= config.human_max_width &&
                height / std::max(width, 1e-3) >= config.human_min_vertical_ratio;

            // A broad wall, wall corner, cabinet, or other static structure
            // touching protected planar points is retained even if its local
            // bounding box happens to look vertical.
            const bool attached_to_structure = hasStructuralSupport(
                sampled, cluster, structural_tree, config);
            if (!human_shape || attached_to_structure) {
                continue;
            }

            ++human_clusters;
            for (const int index : cluster.indices) {
                remove_voxels.insert(voxelKey(
                    sampled->points[static_cast<std::size_t>(index)],
                    config.human_cluster_voxel_size));
            }
        }

        if (remove_voxels.empty()) {
            RCLCPP_INFO(get_logger(), "人体候选聚类: 未发现满足条件的孤立动态簇");
            return input;
        }

        PointCloud::Ptr output(new PointCloud);
        copyCloudMetadata(*input, *output);
        output->points.reserve(input->size());
        for (const auto& point : input->points) {
            if (remove_voxels.find(voxelKey(point, config.human_cluster_voxel_size)) ==
                remove_voxels.end()) {
                output->points.push_back(point);
            }
        }
        output->width = static_cast<std::uint32_t>(output->size());
        output->height = 1;
        output->is_dense = true;

        RCLCPP_INFO(
            get_logger(), "人体候选聚类: 发现=%zu，删除=%zu个体素，点数 %zu -> %zu",
            human_clusters, remove_voxels.size(), input->size(), output->size());
        return output;
    }

    PointCloud::Ptr mergeClouds(
        const PointCloud::Ptr& first, const PointCloud::Ptr& second)
    {
        PointCloud::Ptr output(new PointCloud);
        copyCloudMetadata(*first, *output);
        output->points.reserve(first->size() + second->size());
        output->points.insert(output->points.end(), first->points.begin(), first->points.end());
        output->points.insert(output->points.end(), second->points.begin(), second->points.end());
        output->width = static_cast<std::uint32_t>(output->size());
        output->height = 1;
        output->is_dense = true;
        return output;
    }

    bool processMap(
        const std::string& input_file, const std::string& output_file,
        const CleanerConfig& config)
    {
        if (input_file.empty() || output_file.empty()) {
            RCLCPP_ERROR(get_logger(), "input_pcd 和 output_pcd 不能为空。");
            return false;
        }

        PointCloud::Ptr cloud(new PointCloud);
        if (pcl::io::loadPCDFile<PointType>(input_file, *cloud) == -1) {
            RCLCPP_ERROR(get_logger(), "无法读取文件: %s", input_file.c_str());
            return false;
        }
        RCLCPP_INFO(get_logger(), "原始点数: %zu", cloud->size());

        cloud = sanitizeCloud(cloud);
        if (!ensureCloud(cloud, "异常坐标清理")) {
            return false;
        }

        if (config.voxel_filter_enabled) {
            PointCloud::Ptr filtered = voxelFilter(cloud, config.voxel_size);
            RCLCPP_INFO(
                get_logger(), "可选体素滤波: %zu -> %zu (剔除 %.2f%%)",
                cloud->size(), filtered->size(), removalPercent(cloud->size(), filtered->size()));
            cloud = filtered;
        }

        // Normals are used only for classification here; the final output is
        // re-estimated after all filtering so no stale normal is written.
        if (!estimateNormals(cloud, config.normal_k, "候选分类")) {
            return false;
        }

        auto [structural, candidates] = splitStructural(cloud, config);
        if (config.radius_filter_enabled && !candidates->empty()) {
            candidates = radiusFilter(candidates, config);
        }
        if (!candidates->empty()) {
            candidates = statisticalFilter(candidates, config);
        }
        candidates = removeHumanLikeClusters(candidates, structural, config);

        cloud = mergeClouds(structural, candidates);
        if (!ensureCloud(cloud, "结构保护和动态候选过滤")) {
            return false;
        }

        // Deliberately do not run SOR on the merged cloud. A global SOR pass
        // is the main reason thin wall edges and sparse wall sections vanish.
        if (!estimateNormals(cloud, config.normal_k, "最终输出")) {
            return false;
        }

        if (pcl::io::savePCDFileBinary(output_file, *cloud) == -1) {
            RCLCPP_ERROR(get_logger(), "保存失败: %s", output_file.c_str());
            return false;
        }

        RCLCPP_INFO(
            get_logger(), "清洗成功，最终点数=%zu，文件已保存: %s",
            cloud->size(), output_file.c_str());
        return true;
    }

    bool success_{false};
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MapCleanerNode>();
    const int status = node->success() ? 0 : 1;
    node.reset();
    rclcpp::shutdown();
    return status;
}
