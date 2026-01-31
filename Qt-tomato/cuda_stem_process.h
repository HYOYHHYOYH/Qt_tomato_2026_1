#pragma once
#include <cuda_runtime.h>
#include <stdint.h>
#include "cuda_postprocess.h"
#include <device_launch_parameters.h>

typedef struct
{
    int x;
    int y;
} Point;

/*
stem_mask膨胀、细化、二次膨胀、获取采摘点、获取最高点、获取辅助点、获取采摘点深度、获取原始stem_mask深度、获取二次膨胀mask深度、获取斜率计算用最高点及最低点
*/
void cuda_stem_process(
    const uint8_t* result_mask_gpu,            // 输入mask[GPU]
    uint8_t* mask_dilate_gpu,                  // 膨胀mask[GPU]
    uint8_t* mask_thin_gpu,                    // 细化mask[GPU]
    uint8_t* del_mask_gpu,                     // 临时mask[GPU]
    const Boxes* boxes_gpu,                    // box[GPU]
    int result_num,                            // mask数量
    int width,                                 // mask宽
    int height,                                // mask高
    int kernel_width,                          // 椭圆膨胀核宽
    int kernel_height,                         // 椭圆膨胀核高
    uint8_t* original_img_gpu,                 // 原图像[GPU]
    float* color_gpu,                          // 颜色表[GPU]
    int* class_ids_gpu,                        // 类别[GPU]
    float alpha,                               // mask透明度
    const uint16_t* depth_image_gpu,           // 深度图[GPU]
    uint16_t* pick_point_depth_gpu,            // 采摘点深度[GPU]
    uint16_t* result_mask_mean_depth_gpu,      // 原始mask平均深度[GPU][0-max_depth]
    uint16_t* second_dilate_mask_median_depth_gpu, // 二次膨胀mask于采摘点5x5平均深度[GPU][0-d1]
    int max_depth,                             // 最大深度
    Point* pick_point_gpu,                     // 采摘点[GPU]
    int* stem_state_gpu,                       // Stem状态[GPU]
    Point* highest_point_gpu,                  // 骨架最高点[GPU]
    Point* auxiliary_points_gpu,               // 辅助点[GPU]
    uint8_t* mask_second_dilate_gpu,           // 二次膨胀mask[GPU]
    Point* up_point_gpu,                       // 斜率计算最高点
    Point* down_point_gpu,                     // 斜率计算最低点
    bool compute_leftright_points,             // 是否计算左右端点
    Point* left_point_gpu,                     // 骨架左端点[GPU]
    Point* right_point_gpu,                    // 骨架右端点[GPU]
    float* stem_depth_valid_ratio_gpu,         // stem mask区域有效深度比例[GPU]
    unsigned long long* d_stats_sum_gpu,       // 预分配缓冲区[与stem_depth_valid_ratio_gpu有关]
    unsigned int* d_stats_valid_cnt_gpu,       // 预分配缓冲区[与stem_depth_valid_ratio_gpu有关]
    unsigned int* d_stats_total_cnt_gpu,       // 预分配缓冲区[与stem_depth_valid_ratio_gpu有关]
    cudaStream_t stream);