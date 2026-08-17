from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='map_cleaner',
            executable='map_cleaner_node',
            name='map_cleaner',
            output='screen',
            parameters=[{
                # 原始 PCD 路径
                'input_pcd': '/home/blacklily/saved_maps/1.pcd',
                # 清洗后保存路径
                'output_pcd': '/home/blacklily/saved_maps/1_cleaned.pcd',
                
                # 默认关闭整图体素滤波，避免墙面和稀疏结构被降采样。
                'voxel_size': 0.05,
                'voxel_filter_enabled': False,

                # 保护低曲率平面墙、墙角、地面和台面。
                'structural_protection_enabled': True,
                'horizontal_normal_z_min': 0.70,
                'planar_curvature_max': 0.015,

                # 对非结构候选识别孤立的人体形状簇。
                'human_cluster_filter_enabled': True,
                'human_cluster_voxel_size': 0.10,
                'human_cluster_tolerance': 0.15,
                'human_cluster_min_points': 12,
                'human_min_height': 0.45,
                'human_max_height': 2.60,
                'human_min_width': 0.18,
                'human_max_width': 1.40,
                'human_min_vertical_ratio': 1.15,
                'human_structure_support_radius': 0.12,
                'human_structure_support_ratio': 0.25,
                
                # 去噪强度（如果地图里还有很多散点，可以把 sor_stddev 调小，如 0.8）
                'sor_mean_k': 20,
                'sor_stddev': 1.0,
                # 最终点云法向量估计的邻域点数
                'normal_k': 30,
            }]
        )
    ])
