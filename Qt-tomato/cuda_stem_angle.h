#pragma once
#include <cuda_runtime.h>
#include <device_launch_parameters.h>
#include "cuda_stem_process.h"

// DBSCAN聚类结果结构
struct ClusterResult
{
    int cluster_id;          // 聚类ID（-1表示噪声）
    int point_count;         // 该聚类的点数
};

// 角度计算结果结构（GPU侧）
struct AngleResult
{
    float angle_rad;         // 与相机坐标系x轴正方向夹角（弧度）[0, π]
    float angle_deg;         // 与相机坐标系x轴正方向夹角（角度）[0, 180]
    float direction_x;       // 方向向量x分量
    float direction_z;       // 方向向量z分量
    float robot_direction_x; // 机械臂坐标系：方向向量x分量 (范围[-1,1])
    float robot_direction_y; // 机械臂坐标系：方向向量z分量 (范围[-1,1])
    int robot_stem_direction;  // 机械臂坐标系stem方向 (-1:左, 0:中, 1:右, 2:垂直生长, 3:无效/未知)
    float robot_angle_rad;   // 与机械臂x轴正方向的夹角（弧度）[0, π]
    float robot_angle_deg;   // 与机械臂x轴正方向的夹角（角度）[0, 180]
    bool valid;              // 是否有效
};

/**
 * 主函数：计算骨架左右端点基于深度聚类后在X-Z平面的角度
 * 【修改】增加了horizontal_threshold参数用于判断垂直生长
 */
void cuda_compute_endpoint_angles(
    const uint16_t* depth_image_gpu,
    const Point* left_points_gpu,
    const Point* right_points_gpu,
    const int* stem_state_gpu,
    const int* stem_direction_gpu,
    const float* rotation_matrix_gpu,
    int camera_left_or_right,
    int result_num,
    int width,
    int height,
    float fx,
    float fy,
    float cx,
    float cy,
    int region_size,
    float dbscan_eps,
    int dbscan_min_samples,
    float horizontal_threshold,
    AngleResult* angle_results_gpu,
    const uint8_t* result_mask_gpu,
    const Boxes* boxes_gpu,
    cudaStream_t stream);

/**
 * 使用DA2深度图计算骨架左右端点基于深度聚类后在X-Z平面的角度
 * 【保持不变】不添加horizontal_threshold参数
 */
void cuda_compute_endpoint_angles_model_depth(
    const float* da2_depth_resized_gpu,
    const Point* left_points_gpu,
    const Point* right_points_gpu,
    const int* stem_state_gpu,
    const int* stem_direction_gpu,
    const float* rotation_matrix_gpu,
    int camera_left_or_right,
    int result_num,
    int width,
    int height,
    float fx,
    float fy,
    float cx,
    float cy,
    int region_size,
    float dbscan_eps,
    int dbscan_min_samples,
    AngleResult* angle_results_gpu,
    const uint8_t* result_mask_gpu,
    const Boxes* boxes_gpu,
    cudaStream_t stream);