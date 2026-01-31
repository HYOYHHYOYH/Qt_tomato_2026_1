#pragma once

#include <cuda_runtime.h>
#include <opencv2/opencv.hpp>
#include "cuda_utils.h"



//仿射矩阵
struct AffineMatrix
{
	float value[6];
};

void cuda_preprocess_init(int max_image_size);

void cuda_preprocess_destroy();

void cuda_preprocess(
	uint8_t* imageptr,				//原始图[CPU]
	uint16_t* depthptr,				//深度图[CPU]
	uint8_t* img_buffer_gpu,		//原始图[GPU]
	uint16_t* depth_image_gpu,		//深度图[GPU]
	int input_w,					//原始图宽
	int input_h,					//原始图高
	float* output_buffer,			//模型输入缓冲区，即预处理后图像的储存位置
	int output_w,					//模型输入宽				640
	int output_h,					//模型输入高				640
	AffineMatrix& i2o,				//仿射矩阵 原始图size      ->   模型输入size
	AffineMatrix& o2i,				//仿射矩阵 模型输入size    ->   原始图size
	int prob_map_w,					//prob map宽				160
	int prob_map_h,					//prob map高				160
	AffineMatrix& i2p,				//仿射矩阵 原始图size      ->   prob map size
	AffineMatrix& p2i,				//仿射矩阵 prob map size   ->   原始图size
	cudaStream_t stream);
