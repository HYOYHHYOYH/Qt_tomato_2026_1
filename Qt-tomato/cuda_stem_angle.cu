
#include "cuda_stem_angle.h"
#include <float.h>
#include <stdio.h>

// 最大采样点数（region_size x region_size的上限）
#define MAX_REGION_POINTS 400  // 20*20

// DBSCAN核心函数：判断两点距离
__device__ inline float distance_3d(float x1, float y1, float z1,
    float x2, float y2, float z2)
{
    float dx = x2 - x1;
    float dy = y2 - y1;
    float dz = z2 - z1;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

/**
 * Kernel: 提取端点周围区域的有效深度值并转换为3D坐标（带mask过滤）
 */
__global__ void extract_region_depths_kernel(
    const uint16_t* depth_image_gpu,
    const Point* endpoint_gpu,
    const int* stem_state_gpu,
    const uint8_t* result_mask_gpu,
    const Boxes* boxes_gpu,
    int result_num,
    int width,
    int height,
    float fx,
    float fy,
    float cx,
    float cy,
    int region_size,
    float* points_3d_gpu,        // 输出：3D坐标 (result_num * MAX_REGION_POINTS * 3)
    int* point_counts_gpu)       // 输出：每个mask的有效点数
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    // 只处理状态为3的stem
    if (stem_state_gpu[mask_id] != 3)
    {
        point_counts_gpu[mask_id] = 0;
        return;
    }

    Point endpoint = endpoint_gpu[mask_id];
    if (endpoint.x < 0 || endpoint.y < 0 || endpoint.x >= width || endpoint.y >= height)
    {
        point_counts_gpu[mask_id] = 0;
        return;
    }

    // 获取box范围
    float4 box = boxes_gpu[mask_id].box;
    int box_xmin = max(0, (int)box.x);
    int box_ymin = max(0, (int)box.y);
    int box_xmax = min(width - 1, (int)box.z);
    int box_ymax = min(height - 1, (int)box.w);

    int half_size = region_size / 2;
    int x_min = max(box_xmin, endpoint.x - half_size);
    int x_max = min(box_xmax, endpoint.x + half_size);
    int y_min = max(box_ymin, endpoint.y - half_size);
    int y_max = min(box_ymax, endpoint.y + half_size);

    int count = 0;
    int base_idx = mask_id * MAX_REGION_POINTS;
    int mask_offset = mask_id * width * height;

    // 遍历区域内的像素
    for (int y = y_min; y <= y_max; y++)
    {
        for (int x = x_min; x <= x_max; x++)
        {
            // 检查是否在mask内
            int mask_idx = mask_offset + y * width + x;
            if (result_mask_gpu[mask_idx] == 0) continue;

            int depth_idx = y * width + x;
            uint16_t depth_raw = depth_image_gpu[depth_idx];

            // 深度有效性检查 (深度单位：4*mm)
            if (depth_raw > 0 && count < MAX_REGION_POINTS)
            {
                // 转换为米
                float depth_m = depth_raw / 4000.0f;

                // 像素坐标 -> 3D坐标
                float x_3d = (x - cx) * depth_m / fx;
                float y_3d = (y - cy) * depth_m / fy;
                float z_3d = depth_m;

                // 存储3D坐标
                int point_idx = base_idx + count;
                points_3d_gpu[point_idx * 3 + 0] = x_3d;
                points_3d_gpu[point_idx * 3 + 1] = y_3d;
                points_3d_gpu[point_idx * 3 + 2] = z_3d;

                count++;
            }
        }
    }

    point_counts_gpu[mask_id] = count;
}

/**
 * Kernel: DBSCAN聚类（简化版，每个mask独立处理）
 */
__global__ void dbscan_clustering_kernel(
    const float* points_3d_gpu,
    const int* point_counts_gpu,
    int result_num,
    float eps,
    int min_samples,
    int* labels_gpu,              // 输出：聚类标签 (result_num * MAX_REGION_POINTS)
    int* cluster_sizes_gpu,       // 输出：每个聚类的大小 (result_num * MAX_REGION_POINTS)
    int* largest_cluster_id_gpu)  // 输出：最大聚类的ID (result_num)
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    int count = point_counts_gpu[mask_id];
    if (count < min_samples)
    {
        largest_cluster_id_gpu[mask_id] = -1;
        return;
    }

    int base_idx = mask_id * MAX_REGION_POINTS;

    // 初始化标签为-1（未访问）
    for (int i = 0; i < count; i++)
    {
        labels_gpu[base_idx + i] = -1;
    }

    int cluster_id = 0;

    // DBSCAN算法
    for (int i = 0; i < count; i++)
    {
        if (labels_gpu[base_idx + i] != -1) continue;  // 已访问

        // 获取当前点坐标
        int point_idx = base_idx + i;
        float x1 = points_3d_gpu[point_idx * 3 + 0];
        float y1 = points_3d_gpu[point_idx * 3 + 1];
        float z1 = points_3d_gpu[point_idx * 3 + 2];

        // 找邻域点
        int neighbors[MAX_REGION_POINTS];
        int neighbor_count = 0;

        for (int j = 0; j < count; j++)
        {
            int p_idx = base_idx + j;
            float x2 = points_3d_gpu[p_idx * 3 + 0];
            float y2 = points_3d_gpu[p_idx * 3 + 1];
            float z2 = points_3d_gpu[p_idx * 3 + 2];

            float dist = distance_3d(x1, y1, z1, x2, y2, z2);
            if (dist <= eps)
            {
                neighbors[neighbor_count++] = j;
            }
        }

        // 判断是否为核心点
        if (neighbor_count < min_samples)
        {
            labels_gpu[base_idx + i] = -2;  // 噪声点
            continue;
        }

        // 扩展聚类
        labels_gpu[base_idx + i] = cluster_id;

        for (int k = 0; k < neighbor_count; k++)
        {
            int neighbor_idx = neighbors[k];
            int label = labels_gpu[base_idx + neighbor_idx];

            if (label == -2)  // 噪声点变为边界点
            {
                labels_gpu[base_idx + neighbor_idx] = cluster_id;
            }
            else if (label == -1)  // 未访问点
            {
                labels_gpu[base_idx + neighbor_idx] = cluster_id;
            }
        }

        cluster_id++;
    }

    // 统计每个聚类的大小，找到最大聚类
    int max_size = 0;
    int max_cluster = -1;

    for (int cid = 0; cid < cluster_id; cid++)
    {
        int size = 0;
        for (int i = 0; i < count; i++)
        {
            if (labels_gpu[base_idx + i] == cid)
            {
                size++;
            }
        }
        cluster_sizes_gpu[base_idx + cid] = size;

        if (size > max_size)
        {
            max_size = size;
            max_cluster = cid;
        }
    }

    largest_cluster_id_gpu[mask_id] = max_cluster;
}

/**
 * Kernel: 计算最大聚类的中位数深度
 */
__global__ void compute_cluster_median_depth_kernel(
    const float* points_3d_gpu,
    const int* point_counts_gpu,
    const int* labels_gpu,
    const int* largest_cluster_id_gpu,
    int result_num,
    float* median_depths_gpu)  // 输出：中位数深度 (result_num)
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    int cluster_id = largest_cluster_id_gpu[mask_id];
    if (cluster_id < 0)
    {
        median_depths_gpu[mask_id] = 0.0f;
        return;
    }

    int base_idx = mask_id * MAX_REGION_POINTS;
    int count = point_counts_gpu[mask_id];

    // 收集该聚类的所有z值
    float depths[MAX_REGION_POINTS];
    int depth_count = 0;

    for (int i = 0; i < count; i++)
    {
        if (labels_gpu[base_idx + i] == cluster_id)
        {
            depths[depth_count++] = points_3d_gpu[(base_idx + i) * 3 + 2];
        }
    }

    if (depth_count == 0)
    {
        median_depths_gpu[mask_id] = 0.0f;
        return;
    }

    // 简单排序求中位数（冒泡排序，适用于小数据量）
    for (int i = 0; i < depth_count - 1; i++)
    {
        for (int j = 0; j < depth_count - i - 1; j++)
        {
            if (depths[j] > depths[j + 1])
            {
                float temp = depths[j];
                depths[j] = depths[j + 1];
                depths[j + 1] = temp;
            }
        }
    }

    median_depths_gpu[mask_id] = depths[depth_count / 2];
}

/**
 * 【修改】Kernel: 计算两个端点投影后的角度
 * 增加了水平距离判断，如果小于阈值则标记为垂直生长
 */
__global__ void compute_angle_from_endpoints_kernel(
    const Point* left_points_gpu,
    const Point* right_points_gpu,
    const float* left_median_depths_gpu,
    const float* right_median_depths_gpu,
    const int* stem_state_gpu,
    int result_num,
    float fx,
    float fy,
    float cx,
    float cy,
    float horizontal_threshold,    // 【新增】水平距离阈值
    AngleResult* angle_results_gpu)
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    // 初始化为无效
    angle_results_gpu[mask_id].valid = false;

    if (stem_state_gpu[mask_id] != 3) return;

    Point left_pt = left_points_gpu[mask_id];
    Point right_pt = right_points_gpu[mask_id];

    if (left_pt.x < 0 || right_pt.x < 0) return;

    float depth_left = left_median_depths_gpu[mask_id];
    float depth_right = right_median_depths_gpu[mask_id];

    if (depth_left <= 0.0f || depth_right <= 0.0f) return;

    // 转换为3D坐标
    float x_left = (left_pt.x - cx) * depth_left / fx;
    float y_left = (left_pt.y - cy) * depth_left / fy;  // 【修改】计算y坐标
    float z_left = depth_left;

    float x_right = (right_pt.x - cx) * depth_right / fx;
    float y_right = (right_pt.y - cy) * depth_right / fy;  // 【修改】计算y坐标
    float z_right = depth_right;

    // 【新增】计算水平距离（xy平面）
    float dx_horizontal = x_right - x_left;
    //float dy_horizontal = y_right - y_left;
    //float horizontal_dist = sqrtf(dx_horizontal * dx_horizontal + dy_horizontal * dy_horizontal);
    //修正 20260202
    float dz_horizontal = z_right - z_left;  // ← 改为dz！
    float horizontal_dist = sqrtf(dx_horizontal * dx_horizontal +
        dz_horizontal * dz_horizontal);

    // 【新增】如果水平距离小于阈值，标记为垂直生长
    if (horizontal_dist < horizontal_threshold)
    {
        angle_results_gpu[mask_id].direction_x = 0.0f;
        angle_results_gpu[mask_id].direction_z = 0.0f;
        angle_results_gpu[mask_id].angle_rad = 0.0f;
        angle_results_gpu[mask_id].angle_deg = 0.0f;
        angle_results_gpu[mask_id].valid = true;  // 标记为有效但垂直
        return;
    }

    // 方向向量（X-Z平面）
    float dx = x_right - x_left;
    float dz = z_right - z_left;

    // 计算角度（保持原逻辑）
    float angle_rad = atan2f(dz, dx);  // 范围：[-π, π]

    // 归一化到 [0, π]
    if (angle_rad < 0.0f)
    {
        angle_rad += 3.14159265359f;
    }
    else if (angle_rad > 3.14159265359f)
    {
        angle_rad -= 3.14159265359f;
    }

    float angle_deg = angle_rad * 180.0f / 3.14159265359f;

    // 存储结果
    angle_results_gpu[mask_id].angle_rad = angle_rad;
    angle_results_gpu[mask_id].angle_deg = angle_deg;
    angle_results_gpu[mask_id].direction_x = dx;
    angle_results_gpu[mask_id].direction_z = dz;
    angle_results_gpu[mask_id].valid = true;
}

/**
 * Kernel: 提取端点周围区域的有效深度值并转换为3D坐标 (DA2版本 - 深度单位已经是米，带mask过滤)
 */
__global__ void extract_region_depths_kernel_da2(
    const float* da2_depth_gpu,
    const Point* endpoint_gpu,
    const int* stem_state_gpu,
    const uint8_t* result_mask_gpu,
    const Boxes* boxes_gpu,
    int result_num,
    int width,
    int height,
    float fx,
    float fy,
    float cx,
    float cy,
    int region_size,
    float* points_3d_gpu,        // 输出：3D坐标 (result_num * MAX_REGION_POINTS * 3)
    int* point_counts_gpu)       // 输出：每个mask的有效点数
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    // 只处理状态为3的stem
    if (stem_state_gpu[mask_id] != 3)
    {
        point_counts_gpu[mask_id] = 0;
        return;
    }

    Point endpoint = endpoint_gpu[mask_id];
    if (endpoint.x < 0 || endpoint.y < 0 || endpoint.x >= width || endpoint.y >= height)
    {
        point_counts_gpu[mask_id] = 0;
        return;
    }

    // 获取box范围
    float4 box = boxes_gpu[mask_id].box;
    int box_xmin = max(0, (int)box.x);
    int box_ymin = max(0, (int)box.y);
    int box_xmax = min(width - 1, (int)box.z);
    int box_ymax = min(height - 1, (int)box.w);

    int half_size = region_size / 2;
    int x_min = max(box_xmin, endpoint.x - half_size);
    int x_max = min(box_xmax, endpoint.x + half_size);
    int y_min = max(box_ymin, endpoint.y - half_size);
    int y_max = min(box_ymax, endpoint.y + half_size);

    int count = 0;
    int base_idx = mask_id * MAX_REGION_POINTS;
    int mask_offset = mask_id * width * height;

    // 遍历区域内的像素
    for (int y = y_min; y <= y_max; y++)
    {
        for (int x = x_min; x <= x_max; x++)
        {
            // 检查是否在mask内
            int mask_idx = mask_offset + y * width + x;
            if (result_mask_gpu[mask_idx] == 0) continue;

            int depth_idx = y * width + x;
            float depth_m = da2_depth_gpu[depth_idx];  // DA2深度已经是米

            // 深度有效性检查 
            if (depth_m > 0.0f && count < MAX_REGION_POINTS)
            {
                // 像素坐标 -> 3D坐标
                float x_3d = (x - cx) * depth_m / fx;
                float y_3d = (y - cy) * depth_m / fy;
                float z_3d = depth_m;

                // 存储3D坐标
                int point_idx = base_idx + count;
                points_3d_gpu[point_idx * 3 + 0] = x_3d;
                points_3d_gpu[point_idx * 3 + 1] = y_3d;
                points_3d_gpu[point_idx * 3 + 2] = z_3d;

                count++;
            }
        }
    }

    point_counts_gpu[mask_id] = count;
}

// 方向转换函数（修正版：输出y分量）
__device__ void transform_direction_to_robot(
    float cam_dir_x,
    float cam_dir_z,
    const float* rotation_matrix,  // 3x3旋转矩阵（行优先）
    float& robot_dir_x,
    float& robot_dir_y)
{
    // 相机坐标系方向向量: [cam_dir_x, 0, cam_dir_z]
    // y分量为0因为是水平面投影

    // 应用旋转矩阵：robot_dir = R * cam_dir
    robot_dir_x = rotation_matrix[0] * cam_dir_x +
        rotation_matrix[1] * 0.0f +
        rotation_matrix[2] * cam_dir_z;

    robot_dir_y = rotation_matrix[3] * cam_dir_x +
        rotation_matrix[4] * 0.0f +
        rotation_matrix[5] * cam_dir_z;

    // 归一化（投影到xy平面）
    float norm = sqrtf(robot_dir_x * robot_dir_x + robot_dir_y * robot_dir_y);
    if (norm > 1e-6f) {
        robot_dir_x /= norm;
        robot_dir_y /= norm;
    }
}

/**
 * 【修改】根据相机类型判断相对视角的左右方向
 * 增加了对垂直生长标记的检查
 */
__global__ void compute_robot_direction_kernel(
    AngleResult* angle_results,
    const int* stem_direction_gpu,
    const int* stem_state_gpu,
    int result_num,
    const float* rotation_matrix,
    int camera_type)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= result_num) return;

    // 只处理有效且状态为3的stem
    if (!angle_results[idx].valid || stem_state_gpu[idx] != 3) {
        angle_results[idx].robot_direction_x = 0.0f;
        angle_results[idx].robot_direction_y = 0.0f;
        angle_results[idx].robot_stem_direction = 3;
        angle_results[idx].robot_angle_rad = 0.0f;
        angle_results[idx].robot_angle_deg = 0.0f;
        return;
    }

    // 获取相机坐标系下的方向向量
    float cam_dir_x = angle_results[idx].direction_x;
    float cam_dir_z = angle_results[idx].direction_z;

    // 【新增】检查是否为垂直生长标记（direction_x == 0 && direction_z == 0）
    if (cam_dir_x == 0.0f && cam_dir_z == 0.0f)
    {
        angle_results[idx].robot_direction_x = 0.0f;
        angle_results[idx].robot_direction_y = 0.0f;
        angle_results[idx].robot_stem_direction = 2;  // 垂直生长
        angle_results[idx].robot_angle_rad = 0.0f;
        angle_results[idx].robot_angle_deg = 0.0f;
        return;
    }

    int img_direction = stem_direction_gpu[idx];

    // 根据stem_direction调整方向（确保始终从主干指向果实）
    if (img_direction == -1)
    {
        // 图像中向左生长，需要反转方向
        cam_dir_x = -cam_dir_x;
        cam_dir_z = -cam_dir_z;
    }

    // 转换到机械臂坐标系
    float robot_dir_x, robot_dir_y;
    transform_direction_to_robot(
        cam_dir_x, cam_dir_z,
        rotation_matrix,
        robot_dir_x, robot_dir_y);

    angle_results[idx].robot_direction_x = robot_dir_x;
    angle_results[idx].robot_direction_y = robot_dir_y;

    // 计算角度（xy平面）- 使用与相机系相同的归一化逻辑
    float robot_angle_rad = atan2f(robot_dir_y, robot_dir_x);  // 范围：[-π, π]

    // 归一化到 [0, π]（与相机系完全相同的逻辑）
    if (robot_angle_rad < 0.0f)
    {
        robot_angle_rad += 3.14159265359f;
    }
    else if (robot_angle_rad > 3.14159265359f)
    {
        robot_angle_rad -= 3.14159265359f;
    }

    float robot_angle_deg = robot_angle_rad * 180.0f / 3.14159265359f;

    angle_results[idx].robot_angle_rad = robot_angle_rad;
    angle_results[idx].robot_angle_deg = robot_angle_deg;

    // 判断相对相机视角的左右方向
    const float threshold = 0.1f;

    if (fabsf(robot_dir_x) < threshold) 
    {
        angle_results[idx].robot_stem_direction = 0;
    }
    else 
    {
        int sign = (camera_type == 0) ? -1 : 1;

        if (robot_dir_x * sign > 0) 
        {
            angle_results[idx].robot_stem_direction = 1;
        }
        else 
        {
            angle_results[idx].robot_stem_direction = -1;
        }
    }
}

/**
 * 【修改】主函数实现 - 增加了horizontal_threshold参数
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
    cudaStream_t stream)
{
    if (result_num <= 0) return;

    // 分配临时缓冲区
    float* points_3d_left = nullptr;
    float* points_3d_right = nullptr;
    int* point_counts_left = nullptr;
    int* point_counts_right = nullptr;
    int* labels_left = nullptr;
    int* labels_right = nullptr;
    int* cluster_sizes_left = nullptr;
    int* cluster_sizes_right = nullptr;
    int* largest_cluster_id_left = nullptr;
    int* largest_cluster_id_right = nullptr;
    float* median_depths_left = nullptr;
    float* median_depths_right = nullptr;

    size_t points_size = result_num * MAX_REGION_POINTS * 3 * sizeof(float);
    size_t labels_size = result_num * MAX_REGION_POINTS * sizeof(int);

    cudaMalloc(&points_3d_left, points_size);
    cudaMalloc(&points_3d_right, points_size);
    cudaMalloc(&point_counts_left, result_num * sizeof(int));
    cudaMalloc(&point_counts_right, result_num * sizeof(int));
    cudaMalloc(&labels_left, labels_size);
    cudaMalloc(&labels_right, labels_size);
    cudaMalloc(&cluster_sizes_left, labels_size);
    cudaMalloc(&cluster_sizes_right, labels_size);
    cudaMalloc(&largest_cluster_id_left, result_num * sizeof(int));
    cudaMalloc(&largest_cluster_id_right, result_num * sizeof(int));
    cudaMalloc(&median_depths_left, result_num * sizeof(float));
    cudaMalloc(&median_depths_right, result_num * sizeof(float));

    dim3 block(256);
    dim3 grid((result_num + block.x - 1) / block.x);

    // 提取左端点区域深度
    extract_region_depths_kernel << <grid, block, 0, stream >> > (
        depth_image_gpu, left_points_gpu, stem_state_gpu, result_mask_gpu,
        boxes_gpu, result_num, width, height, fx, fy, cx, cy, region_size,
        points_3d_left, point_counts_left);

    // 提取右端点区域深度
    extract_region_depths_kernel << <grid, block, 0, stream >> > (
        depth_image_gpu, right_points_gpu, stem_state_gpu, result_mask_gpu,
        boxes_gpu, result_num, width, height, fx, fy, cx, cy, region_size,
        points_3d_right, point_counts_right);

    // DBSCAN聚类（左）
    dbscan_clustering_kernel << <grid, block, 0, stream >> > (
        points_3d_left, point_counts_left, result_num, dbscan_eps, dbscan_min_samples,
        labels_left, cluster_sizes_left, largest_cluster_id_left);

    // DBSCAN聚类（右）
    dbscan_clustering_kernel << <grid, block, 0, stream >> > (
        points_3d_right, point_counts_right, result_num, dbscan_eps, dbscan_min_samples,
        labels_right, cluster_sizes_right, largest_cluster_id_right);

    // 计算中位数深度（左）
    compute_cluster_median_depth_kernel << <grid, block, 0, stream >> > (
        points_3d_left, point_counts_left, labels_left, largest_cluster_id_left,
        result_num, median_depths_left);

    // 计算中位数深度（右）
    compute_cluster_median_depth_kernel << <grid, block, 0, stream >> > (
        points_3d_right, point_counts_right, labels_right, largest_cluster_id_right,
        result_num, median_depths_right);

    // 【修改】计算角度 - 传入horizontal_threshold参数
    compute_angle_from_endpoints_kernel << <grid, block, 0, stream >> > (
        left_points_gpu, right_points_gpu,
        median_depths_left, median_depths_right,
        stem_state_gpu, result_num, fx, fy, cx, cy,
        horizontal_threshold,  // 【新增】传递阈值参数
        angle_results_gpu);

    // 计算机械臂坐标系角度和方向
    dim3 block_dir(256);
    dim3 grid_dir((result_num + block_dir.x - 1) / block_dir.x);
    compute_robot_direction_kernel << <grid_dir, block_dir, 0, stream >> > (
        angle_results_gpu,
        stem_direction_gpu,
        stem_state_gpu,
        result_num,
        rotation_matrix_gpu,
        camera_left_or_right);

    // 释放临时缓冲区
    cudaFree(points_3d_left);
    cudaFree(points_3d_right);
    cudaFree(point_counts_left);
    cudaFree(point_counts_right);
    cudaFree(labels_left);
    cudaFree(labels_right);
    cudaFree(cluster_sizes_left);
    cudaFree(cluster_sizes_right);
    cudaFree(largest_cluster_id_left);
    cudaFree(largest_cluster_id_right);
    cudaFree(median_depths_left);
    cudaFree(median_depths_right);
}

/**
 * 【保持不变】主函数实现 (DA2版本) - 不添加horizontal_threshold参数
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
    cudaStream_t stream)
{
    if (result_num <= 0) return;

    // 分配临时缓冲区
    float* points_3d_left = nullptr;
    float* points_3d_right = nullptr;
    int* point_counts_left = nullptr;
    int* point_counts_right = nullptr;
    int* labels_left = nullptr;
    int* labels_right = nullptr;
    int* cluster_sizes_left = nullptr;
    int* cluster_sizes_right = nullptr;
    int* largest_cluster_id_left = nullptr;
    int* largest_cluster_id_right = nullptr;
    float* median_depths_left = nullptr;
    float* median_depths_right = nullptr;

    size_t points_size = result_num * MAX_REGION_POINTS * 3 * sizeof(float);
    size_t labels_size = result_num * MAX_REGION_POINTS * sizeof(int);

    cudaMalloc(&points_3d_left, points_size);
    cudaMalloc(&points_3d_right, points_size);
    cudaMalloc(&point_counts_left, result_num * sizeof(int));
    cudaMalloc(&point_counts_right, result_num * sizeof(int));
    cudaMalloc(&labels_left, labels_size);
    cudaMalloc(&labels_right, labels_size);
    cudaMalloc(&cluster_sizes_left, labels_size);
    cudaMalloc(&cluster_sizes_right, labels_size);
    cudaMalloc(&largest_cluster_id_left, result_num * sizeof(int));
    cudaMalloc(&largest_cluster_id_right, result_num * sizeof(int));
    cudaMalloc(&median_depths_left, result_num * sizeof(float));
    cudaMalloc(&median_depths_right, result_num * sizeof(float));

    dim3 block(256);
    dim3 grid((result_num + block.x - 1) / block.x);

    // 提取左端点区域深度 (DA2版本)
    extract_region_depths_kernel_da2 << <grid, block, 0, stream >> > (
        da2_depth_resized_gpu, left_points_gpu, stem_state_gpu, result_mask_gpu,
        boxes_gpu, result_num, width, height, fx, fy, cx, cy, region_size,
        points_3d_left, point_counts_left);

    // 提取右端点区域深度 (DA2版本)
    extract_region_depths_kernel_da2 << <grid, block, 0, stream >> > (
        da2_depth_resized_gpu, right_points_gpu, stem_state_gpu, result_mask_gpu,
        boxes_gpu, result_num, width, height, fx, fy, cx, cy, region_size,
        points_3d_right, point_counts_right);

    // DBSCAN聚类（左）
    dbscan_clustering_kernel << <grid, block, 0, stream >> > (
        points_3d_left, point_counts_left, result_num, dbscan_eps, dbscan_min_samples,
        labels_left, cluster_sizes_left, largest_cluster_id_left);

    // DBSCAN聚类（右）
    dbscan_clustering_kernel << <grid, block, 0, stream >> > (
        points_3d_right, point_counts_right, result_num, dbscan_eps, dbscan_min_samples,
        labels_right, cluster_sizes_right, largest_cluster_id_right);

    // 计算中位数深度（左）
    compute_cluster_median_depth_kernel << <grid, block, 0, stream >> > (
        points_3d_left, point_counts_left, labels_left, largest_cluster_id_left,
        result_num, median_depths_left);

    // 计算中位数深度（右）
    compute_cluster_median_depth_kernel << <grid, block, 0, stream >> > (
        points_3d_right, point_counts_right, labels_right, largest_cluster_id_right,
        result_num, median_depths_right);

    // 计算角度 - DA2版本不传入horizontal_threshold，使用原有kernel
    // 这里需要一个不带threshold的kernel版本，或者传入一个非常小的值（如0.0f）
    compute_angle_from_endpoints_kernel << <grid, block, 0, stream >> > (
        left_points_gpu, right_points_gpu,
        median_depths_left, median_depths_right,
        stem_state_gpu, result_num, fx, fy, cx, cy,
        0.0f,  // DA2版本不进行水平距离过滤
        angle_results_gpu);

    // 计算机械臂坐标系角度和方向
    dim3 block_dir(256);
    dim3 grid_dir((result_num + block_dir.x - 1) / block_dir.x);
    compute_robot_direction_kernel << <grid_dir, block_dir, 0, stream >> > (
        angle_results_gpu,
        stem_direction_gpu,
        stem_state_gpu,
        result_num,
        rotation_matrix_gpu,
        camera_left_or_right);

    // 释放临时缓冲区
    cudaFree(points_3d_left);
    cudaFree(points_3d_right);
    cudaFree(point_counts_left);
    cudaFree(point_counts_right);
    cudaFree(labels_left);
    cudaFree(labels_right);
    cudaFree(cluster_sizes_left);
    cudaFree(cluster_sizes_right);
    cudaFree(largest_cluster_id_left);
    cudaFree(largest_cluster_id_right);
    cudaFree(median_depths_left);
    cudaFree(median_depths_right);
}