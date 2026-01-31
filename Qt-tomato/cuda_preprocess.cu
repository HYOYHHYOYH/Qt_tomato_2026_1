#include "cuda_preprocess.h"
#include "device_launch_parameters.h"
#include <stdio.h>

static uint8_t* img_buffer_host = nullptr;				//RGB图
static uint16_t* depth_buffer_host = nullptr;			//深度图



void cuda_preprocess_init(int max_image_size)
{
	//在页锁定内存上分配内存。页锁定内存位于RAM上，无法分页在硬盘上，它可以直接被GPU访问，提高GPU和RAM的数据传输效率
	CUDA_CHECK(cudaMallocHost(&img_buffer_host, 3 * max_image_size));
	CUDA_CHECK(cudaMallocHost(&depth_buffer_host, sizeof(uint16_t) * max_image_size));

	/*
	内存(RAM)分为2种：普通内存和页锁定内存
	1、普通内存(可分页内存)：操作系统和程序通常使用的内存。当程序请求内存时，操作系统会在虚拟内存中分配空间，
	操作系统会负责将这些虚拟内存映射到物理内存（RAM）中的某个位置，可以被操作系统分页到硬盘上进行交换，尤其在内存不足时。

	2、页锁定内存：操作系统特别分配的一部分内存，它无法被分页到硬盘上，它始终驻留在物理内存（RAM）中。
	页锁定内存的一个重要特点是它可以被直接访问，而不需要通过传统的内存复制机制
	*/
}


void cuda_preprocess_destroy()
{
	if (img_buffer_host != nullptr)
	{
		CUDA_CHECK(cudaFreeHost(img_buffer_host));
		img_buffer_host = nullptr;
	}
}




__global__ void warp_affine_kernel(
	uint8_t* input_img_buffer, int input_img_line_size,
	int input_w, int input_h, float* output_img_buffer,
	int output_w, int output_h, uint8_t padding_value, AffineMatrix o2i, int edge)
{
	//线程全局ID，也为当前线程处理的像素的位置
	int position = blockDim.x * blockIdx.x + threadIdx.x;

	if (position >= edge)
	{
		return;
	}

	float m_x1 = o2i.value[0];
	float m_y1 = o2i.value[1];
	float m_z1 = o2i.value[2];
	float m_x2 = o2i.value[3];
	float m_y2 = o2i.value[4];
	float m_z2 = o2i.value[5];

	//当前线程处理的像素的坐标
	int dx = position % output_w;   //w方向
	int dy = position / output_w;   //h方向

	//使用逆仿射变换计算输入图像的坐标位置
	//float i_x = m_x1 * dx + m_y1 * dy + m_z1 - 0.5f;
	//float i_y = m_x2 * dx + m_y2 * dy + m_z2 - 0.5f;
	//float i_x = m_x1 * dx + m_y1 * dy + m_z1;
	//float i_y = m_x2 * dx + m_y2 * dy + m_z2;
	float i_x = m_x1 * dx + m_y1 * dy + m_z1 + 0.5f;
	float i_y = m_x2 * dx + m_y2 * dy + m_z2 + 0.5f;



	//    B   G   R
	float c0, c1, c2;

	//边界检查
	//填充
	if (i_x < 0 || i_y < 0 || i_x >= input_w || i_y >= input_h)
	{
		c0 = padding_value;
		c1 = padding_value;
		c2 = padding_value;
	}
	else
	{
		//双线性插值
		int y_low = floorf(i_y);
		int x_low = floorf(i_x);
		int y_high = y_low + 1;
		int x_high = x_low + 1;

		float u = i_x - x_low;
		float v = i_y - y_low;

		//权重
		float w1 = (1 - u) * (1 - v);  //左上角
		float w2 = u * (1 - v);        //右上角
		float w3 = v * (1 - u);        //左下角
		float w4 = u * v;			   //右下角

		uint8_t value[3] = { padding_value,padding_value,padding_value };
		uint8_t* v1 = value;  //左上角
		uint8_t* v2 = value;  //右上角
		uint8_t* v3 = value;  //左下角
		uint8_t* v4 = value;  //右下角

		if (y_low >= 0 && y_low < input_h)
		{
			if (x_low >= 0 && x_low < input_w)
			{
				v1 = input_img_buffer + y_low * input_img_line_size + x_low * 3;
			}
			if (x_high >= 0 && x_high < input_w)
			{
				v2 = input_img_buffer + y_low * input_img_line_size + x_high * 3;
			}
		}

		if (y_high > 0 && y_high < input_h)
		{
			if (x_low >= 0 && x_low < input_w)
			{
				v3 = input_img_buffer + y_high * input_img_line_size + x_low * 3;
			}
			if (x_high >= 0 && x_high < input_w)
			{
				v4 = input_img_buffer + y_high * input_img_line_size + x_high * 3;
			}
		}
		c0 = w1 * v1[0] + w2 * v2[0] + w3 * v3[0] + w4 * v4[0];  //B
		c1 = w1 * v1[1] + w2 * v2[1] + w3 * v3[1] + w4 * v4[1];  //G
		c2 = w1 * v1[2] + w2 * v2[2] + w3 * v3[2] + w4 * v4[2];  //R
	}

	// BGR -> RGB
	float c = c0;
	c0 = c2;
	c2 = c;

	// normalization
	c0 = c0 / 255.0f;
	c1 = c1 / 255.0f;
	c2 = c2 / 255.0f;

	// 将处理后的像素值写入目标内存   通道优先 HWC=>CHW (OPENCV读取默认储存存储布局是 ​​HWC格式 即BGRBGRBGR  需改为RRRGGGBBB)
	int channel_size = output_h * output_w;
	output_img_buffer[dy * output_w + dx] = c0;
	output_img_buffer[channel_size + dy * output_w + dx] = c1;
	output_img_buffer[2 * channel_size + dy * output_w + dx] = c2;
}



void cuda_preprocess(
	uint8_t* imageptr,
	uint16_t* depthptr,
	uint8_t* img_buffer_gpu,
	uint16_t* depth_image_gpu,
	int input_w,
	int input_h,
	float* output_buffer,
	int output_w,
	int output_h,
	AffineMatrix& i2o,
	AffineMatrix& o2i,
	int prob_map_w,
	int prob_map_h,
	AffineMatrix& i2p,
	AffineMatrix& p2i,
	cudaStream_t stream)
{
	int input_image_size = 3 * input_h * input_w;
	int depth_image_size = sizeof(uint16_t) * input_h * input_w;

	//将RGB图像数据copy到页锁定内存
	memcpy(img_buffer_host, imageptr, input_image_size);
	//将RGB图像数据从页锁定内存copy到gpu上,异步传输
	CUDA_CHECK(cudaMemcpyAsync(img_buffer_gpu, img_buffer_host, input_image_size, cudaMemcpyHostToDevice, stream));

	//将深度图像数据copy到页锁定内存
	memcpy(depth_buffer_host, depthptr, depth_image_size);
	//将RGB图像数据从页锁定内存copy到gpu上,异步传输
	CUDA_CHECK(cudaMemcpyAsync(depth_image_gpu, depth_buffer_host, depth_image_size, cudaMemcpyHostToDevice, stream));

	//缩放因子
	float scale = min(output_h / (float)input_h, output_w / (float)input_w);

	i2o.value[0] = scale;
	i2o.value[1] = 0;
	i2o.value[2] = (output_w - input_w * scale) * 0.5;
	i2o.value[3] = 0;
	i2o.value[4] = scale;
	i2o.value[5] = (output_h - input_h * scale) * 0.5;

	cv::Mat m2x3_i2o(2, 3, CV_32F, i2o.value);
	cv::Mat m2x3_o2i(2, 3, CV_32F, o2i.value);

	//仿射变换逆矩阵
	cv::invertAffineTransform(m2x3_i2o, m2x3_o2i);

	memcpy(o2i.value, m2x3_o2i.ptr<float>(0), sizeof(o2i.value));


	//仿射变换（i2p）与 仿射变换（p2i） 
	/*********************************************************************************************************************************/
	// 1、构建 prob_map -> output 缩放矩阵（仿射变换）
	float scale_x = (float)output_w / prob_map_w;
	float scale_y = (float)output_h / prob_map_h;

	AffineMatrix p2o;
	p2o.value[0] = scale_x;
	p2o.value[1] = 0;
	p2o.value[2] = 0;
	p2o.value[3] = 0;
	p2o.value[4] = scale_y;
	p2o.value[5] = 0;

	cv::Mat m2x3_p2o(2, 3, CV_32F, p2o.value); // prob_map → output

	// 齐次化 input -> output 和 prob -> output
	cv::Mat m3x3_i2o, m3x3_p2o;
	cv::vconcat(m2x3_i2o, cv::Mat::zeros(1, 3, CV_32F), m3x3_i2o);
	cv::vconcat(m2x3_p2o, cv::Mat::zeros(1, 3, CV_32F), m3x3_p2o);
	m3x3_i2o.at<float>(2, 2) = 1.0f;
	m3x3_p2o.at<float>(2, 2) = 1.0f;

	// input -> prob_map = (prob_map -> output)^-1 * (input -> output)
	cv::Mat m3x3_o2p; // output -> prob_map
	cv::invert(m3x3_p2o, m3x3_o2p);
	cv::Mat m3x3_i2p = m3x3_o2p * m3x3_i2o;

	cv::Mat m2x3_i2p = m3x3_i2p.rowRange(0, 2);
	memcpy(i2p.value, m2x3_i2p.ptr<float>(0), sizeof(i2p.value));

	cv::Mat m2x3_p2i;
	cv::invertAffineTransform(m2x3_i2p, m2x3_p2i);
	memcpy(p2i.value, m2x3_p2i.ptr<float>(0), sizeof(p2i.value));
	/*********************************************************************************************************************************/

	int num_threads = output_h * output_w;			     //总线程数
	int threads = 512;								     //每一个线程块含有的线程数
	int blocks = ceil(num_threads / (float)threads);     //线程块数量


	warp_affine_kernel << <blocks, threads, 0, stream >> > (
		img_buffer_gpu, input_w * 3, input_w, input_h,
		output_buffer, output_w, output_h, 128, o2i, num_threads);
}

