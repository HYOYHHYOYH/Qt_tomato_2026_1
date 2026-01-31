#pragma once
#include "cuda_utils.h"
#include <cuda_runtime.h>
#include <thrust/sort.h>
#include <thrust/sequence.h>
#include <algorithm>
#include <stdio.h>
#include <cublas_v2.h>
#include <opencv2/opencv.hpp>
#include <opencv2/cudaarithm.hpp>
#include <opencv2/core/cuda.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <opencv2/cudawarping.hpp>
#include <npp.h>
#include "device_launch_parameters.h"
#include "cuda_preprocess.h"
using namespace std;


struct Result
{
    float xmin;
    float ymin;
    float xmax;
    float ymax;
    float conf;
    int class_id;
    float mask_weight[32];
};


struct Boxes
{
    float4 box; // (xmin, ymin, xmax, ymax)
};


struct Mask_weight
{
    float data[32];
};


struct Result_box
{
    float xmin;
    float ymin;
    float xmax;
    float ymax;
    float conf;
    int class_id;
};


void cuda_postprocess_init(
    int max_detections,                         //最大检测数
    int max_anchors_filter,                     //低分过滤后 anchor 上限
    int prob_map_channel,                       //prob_map_channel                  32
    int prob_map_h,                             //prob_map_h                        160
    int prob_map_w,                             //prob_map_w                        160
    int model_input_h,                          //模型输入高                        640
    int model_input_w);                         //模型输入框                        640


void cuda_postprocess(
    float* infer_detecthead_output_buffer,      //模型输出detect_head               1*8400*(prob_map_channel+4)
    float* infer_maskhead_output_buffer,        //模型输出mask_head                 1*prob_map_channel*prob_map_w*prob_map_h
    int num_anchors,                            //模型输出detect_head anchor数      8400
    int max_anchors_filter,                     //最大低分过滤后检测数
    int num_classes,                            //类别数
    float conf_thres,                           //置信度阈值
    float nms_thres,                            //nms阈值
    int max_detections,                         //最大检测数
    int prob_map_channel,                       //prob_map_channel                  32
    int prob_map_h,                             //prob_map_h                        160
    int prob_map_w,                             //prob_map_w                        160
    int model_input_h,                          //模型输入高                        640
    int model_input_w,                          //模型输入宽                        640
    int original_img_h,                         //原始图像高
    int original_img_w,                         //原始图像宽
    AffineMatrix output_to_input,               //输出转输入仿射矩阵
    AffineMatrix input_to_prob,                 //输入转prob_map仿射矩阵
    int& result_stem_num,                       //stem检测数量
    int& result_tomato_num,                     //tomato检测数量
    Boxes* result_stem_box,                     //stem检测框的位置
    Boxes* result_tomato_box,                   //tomato检测框的位置
    float* result_stem_conf,                    //stem检测框的分数
    float* result_tomato_conf,                  //tomato检测框的分数
    int* result_stem_class_id,                  //stem检测框的类别ID
    int* result_tomato_class_id,                //tomato检测框的类别ID
    uint8_t* result_stem_mask,                  //stem检测框的掩码
    cudaStream_t stream);





void cuda_postprocess_destroy();