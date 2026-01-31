#pragma once
#pragma once
#include <opencv2/opencv.hpp>
#include <opencv2/core/cuda.hpp>
#include <NvInfer.h>
#include <iostream>
#include <fstream>
#include <memory>
#include <vector>
#include <string>
#include <thread>
#include <chrono>
#include "cuda_utils.h"
#include "cuda_preprocess.h"
#include "cuda_postprocess.h"
#include "cuda_stem_process.h"
#include "stem_tomato_matching.h"
#include <librealsense2/rs.hpp>
using namespace std;
#include "cuda_stem_angle.h"



#include <random>      // 随机数生成
#include <string>      // 字符串操作
#include <direct.h>    // Windows目录操作
#include <io.h>        // 检查文件/目录是否存在



struct DetectionResult
{
	int stem_num;                                      // stem检测的数量
	vector<Boxes> stem_boxes;                          // stem检测框的位置
	vector<float> stem_confidences;                    // stem检测框的分数
	vector<int> stem_class_ids;                        // stem检测框的类别
	vector<int> stem_state;                            // stem状态 [[0:与tomato匹配失败  1：与tomato匹配成功  2：匹配成功基础上无采摘点  3：匹配成功基础上有采摘点  4：最终可采摘]]
	vector<int> stem_direction;                        // stem朝向[RGB图像上]
	vector<float> stem_depth_valid_ratio;			   // stem mask区域内像素有效深度比例

	int tomato_num;                                    // tomato检测数量
	vector<Boxes> tomato_boxes;                        // tomato检测框位置
	vector<float> tomato_confidences;				   // tomato检测框分数
	vector<int> tomato_class_ids;                      // tomato检测框类别
	vector<int> tomato_state;                          // tomato状态

	vector<Point> pick_points;                         // 采摘点坐标
	vector<Point> auxiliary_points;                    // 辅助点坐标
	vector<Point> up_points;                           // 计算斜率用上端点
	vector<Point> down_points;                         // 计算斜率用下端点

	vector<uint16_t> pick_point_depth;                 // 采摘点深度(采摘点在深度图直接映射)
	vector<uint16_t> second_dilate_mask_mean_depth;    // 二次膨胀mask平均深度

	cv::Mat original_image;                            // 原始图像

	vector<double> end_tool_rotate_angle;			   // 末端执行器旋转角度[roll]
	vector<double> end_tool_rotate_angle_1;			   // 末端执行器旋转角度[Yaw][机械臂坐标系]
	vector<double> end_tool_rotate_angle_1_camera;     // 末端执行器旋转角度[Yaw][相机坐标系]
	vector<double> end_tool_rotate_angle_1_camera_depth_model;			// 末端执行器旋转角度[Yaw][相机坐标系][深度模型]
	vector<int> angle_source;                          // 角度来源 (0:原始深度图, 1:深度估计模型, 2:无效)


	vector<uint16_t> pick_point_depth_real;            // 采摘点深度(实际采摘点深度值，单位：4*mm)(经过pick_point_depth与second_dilate_mask_mean_depth运算得到)
	vector<cv::Point3f> robot_pick_points;             // 采摘点在机械臂坐标系下的坐标(单位：m)

	vector<int> robot_stem_direction;                  // 机械臂坐标系stem方向 (-1:左, 0:中, 1:右, 2:垂直生长, 3:无效/未知)[左/右采摘则朝向左/右侧，左/右手为左/右侧]

	int pickable_num;								   // 可采摘番茄数量，即 stem_state=4 数量
};



const float color_cpu[20][3] = {
	//  B       G       R
	{1.00f, 0.50f, 0.00f},  // 天蓝
	{0.90f, 0.90f, 0.00f},  // 青蓝
	{0.93f, 0.75f, 0.30f},  // 蓝绿调浅青
	{0.55f, 0.35f, 0.94f},  // 蓝紫调玫红
	{0.80f, 0.20f, 0.50f},  // 品紫
	{0.43f, 0.32f, 0.25f},  // 冷灰
	{0.00f, 0.60f, 1.00f},  // 标准OpenCV橙
	{0.72f, 0.84f, 0.00f},  // 荧光绿
	{0.30f, 0.10f, 0.90f},  // 深品蓝
	{0.20f, 0.80f, 0.20f},  // 纯绿
	{0.75f, 0.00f, 0.75f},  // 正品红
	{0.00f, 0.65f, 0.85f},  // 金橙
	{0.60f, 0.20f, 0.40f},  // 酒红
	{0.45f, 0.62f, 0.00f},  // 深草绿
	{0.20f, 0.50f, 0.95f},  // 暖橙
	{0.50f, 0.30f, 0.10f},  // 棕褐
	{0.00f, 0.80f, 0.80f},  // 亮黄
	{0.60f, 0.30f, 0.70f},  // 紫灰
	{0.80f, 0.40f, 0.20f},  // 钴蓝
	{0.90f, 0.90f, 0.90f}   // 白灰
};

const vector<string> class_names = { "stem","tomato" };




class YOLOv11
{
public:
	YOLOv11(string model_path, string depth_model_path, nvinfer1::ILogger& logger);
	~YOLOv11();

	void preprocess(cv::Mat& image, cv::Mat& depth);
	void postprocess();
	void infer();
	void stem_process();
	bool get_result(cv::Mat& rgb_image, cv::Mat& depth_image, DetectionResult& result, const rs2_intrinsics& intrinColor, const float eye_to_hand_matrix[4][4], bool use_cuda_graph = true);


	void infer_with_graph();						//CUDA Graph推理
	void capture_cuda_graph();						//捕获CUDA Graph
	void launch_cuda_graph();						//启动CUDA Graph

	int getInput_w();
	int getInput_h();
	int get_stem_num_detections();
	int get_tomato_num_detections();
	void perform_matching();						//执行stem和tomato匹配
	void get_stem_direction();						//获取stem生长方向

	void get_end_tool_rotate_angle(DetectionResult& result);					//获取末端执行器旋转角度[Roll]
	void get_end_tool_rotate_angle_1(DetectionResult& result);					//获取末端执行器旋转角度[Yaw]

	void get_pick_points_to_robotcoordinates(DetectionResult& result,			//获取采摘点在机械臂坐标系下坐标
		const rs2_intrinsics& intrinColor, const float eye_to_hand_matrix[4][4], int mode);

	void init_rotation_matrix(const float eye_to_hand_matrix[4][4]);			//初始化手眼标定矩阵


private:
	void init(string model_path, string depth_model_path, nvinfer1::ILogger& logger);

	float* gpu_buffers[3];							//指向模型输入输出缓冲区的指针(0 输入   1 detect head   2 segment head)  模型输入缓冲区应该存储预处理之后的图片   定义一个​数组，其中每个元素都是一个 float*      想要在 GPU 上分配存储int类型的内存，那么该指针就应该为int*  和运行内存一样

	uint8_t* original_image_gpu;					//原始图像[GPU]
	uint16_t* depth_image_gpu;						//深度图[GPU]

	float* rotation_matrix_gpu = nullptr;			//手眼标定矩阵[GPU]

	float* color_gpu;								//颜色表[GPU]

	int original_image_h;							//原始图像高
	int original_image_w;							//原始图像宽

	const int max_depth = 6000;						//depth上界(单位：4*mm)
	const int pick_min_depth = 800;                 //采摘点在机械臂坐标系下最小depth(单位：4*mm)
	const int pick_max_depth = 6000;                //采摘点在机械臂坐标系下最大depth(单位：4*mm)
	float pick_robotcoordinates_y = 0.725f;			//采摘点在机械臂坐标系下最大y坐标最大允许范围(单位：m)
	float pick_robotcoordinates_z = 0.015f;			//采摘点在机械臂坐标系下最大z坐标最大允许范围(单位：m)

	//图像边缘区域过滤(采摘点位于该区域内stem_state
	//不为4(不采摘)---get_pick_points_to_robotcoordinates)
	float left_cut_w = 0.2f;						//左侧裁剪区域宽度比例
	float right_cut_w = 0.2f;						//右侧裁剪区域宽度比例
	float left_down_cut_w = 0.2f;					//左下角裁剪区域宽度比例 
	float left_down_cut_h = 0.2f;					//左下角裁剪区域高度比例 
	float right_down_cut_w = 0.2f;					//右下角裁剪区域宽度比例 
	float right_down_cut_h = 0.2f;					//右下角裁剪区域高度比例 
	float bottom_triangle_cut_h = 0.20f;			//底部三角形危险区域高度比例[左下角、右下角、右小角上移图像h*bottom_triangle_cut_h]

	int end_tool_yaw_angle_camera_mode = 2;         //end_tool_rotate_angle_1_camera来源[0:原始深度图   1:深度估计模型   2:根据stam mask有效深度比例选择]
	float depth_valid_ratio_threshold = 0.6f;       //用于end_tool_yaw_angle_camera_mode = 2 stam mask有效深度比例阈值

	//模型参数
	int input_h;									//模型输入高
	int input_w;									//模型输入宽
	int detection_attribute_size;					//大小为 nc+4   对于640输入:结果tensorrt大小为  1,nc+4+32,8400
	int num_anchors;								//对于640输入:8400   即anchor的数量
	int num_classes;								//类别数
	const int MAX_IMAGE_SIZE = 2048 * 2048;			//输入图像最大尺寸
	const int max_detections = 30;				    //nms之后的最大检测量
	const int max_anchors_filter = 1000;			//经过过滤低置信度框之后的最大anchors数量
	int prob_map_channel;							//segment head的prob map channel  对于640输入:32
	int prob_map_h;									//prob map高  对于640输入:160						
	int prob_map_w;									//prob map宽  对于640输入:160

	float conf_threshold = 0.30f;
	float nms_threshold = 0.30f;

	AffineMatrix input_2_output;					//仿射变换矩阵  original_image_size  ---->  model_input_size
	AffineMatrix output_2_input;					//仿射变换矩阵	model_input_size  ---->  original_image_size

	AffineMatrix input_2_prob;						//仿射变换矩阵  original_image_size  ---->  prob_map_size
	AffineMatrix prob_2_input;						//仿射变换矩阵  prob_map_size  ---->  original_image_size

	float stem_hw_ratio_threshold = 3.0f;			//stem高宽比阈值(大于此值则stem_direction_gpu=0，即垂直生长)[2D图像层面]

	float horizontal_threshold = 0.015f;			//水平距离阈值(m)，小于此值则stem为垂直生长[3D层面 机械臂坐标系下]

	// 结果[GPU]
	int result_stem_num;                           // Stem检测数量
	int result_tomato_num;                         // Tomato检测数量
	Boxes* result_stem_box_gpu;                    // Stem检测框位置
	Boxes* result_tomato_box_gpu;                  // Tomato检测框位置
	float* result_stem_conf_gpu;                   // Stem检测框分数
	float* result_tomato_conf_gpu;                 // Tomato检测框分数
	int* result_stem_class_id_gpu;                 // Stem检测框类别    [后处理后全部为 0]
	int* result_tomato_class_id_gpu;               // Tomato检测框类别  [后处理后全部为 1]
	uint8_t* result_stem_mask_gpu;                 // Stem二值化掩码 [0/255]
	float* stem_depth_valid_ratio_gpu;		       // stem深度有效比例[GPU]

	int* stem_match_tomato_gpu;                    // Stem匹配的Tomato索引[GPU] [-1:未成功匹配的stem  其他:对应的tomato索引]
	int* stem_state_gpu;					       // Stem状态[GPU]   [0:与tomato匹配失败  1：与tomato匹配成功  2：匹配成功基础上无采摘点  3：匹配成功基础上有采摘点]
	int* tomato_state_gpu;				           // Tomato状态[GPU] [0:与stem匹配失败  1：与stem匹配成功]
	int* stem_direction_gpu;					   // Stem朝向[GPU]   [0:stem垂直生长  -1：stem向左生长 tmato_box位于stem_box左边  1：stem向右生长 tmato_box位于stem_box右边  2：未匹配成功的stem 占位]

	StemTomatoMatcher* matcher;						// 匹配器

	uint8_t* mask_dilate_gpu;						//result_stem_mask_gpu形态学膨胀(result_stem_num * original_image_h * original_image_w)[0/255]
	uint8_t* mask_thin_gpu;							//mask_dilate_gpu细化(result_stem_num * original_image_h * original_image_w)[0/255]
	uint8_t* mask_second_dilate_gpu;				//mask_thin_gpu形态学膨胀(result_stem_num * original_image_h * original_image_w)(stem_state_gpu==3才存在)[0/255]
	uint8_t* del_mask_gpu;							//细化临时内存(result_stem_num * original_image_h * original_image_w)[0/1]
	Point* pick_point_gpu;							//采摘点坐标
	Point* highest_point_gpu;						//细化骨架最高点
	Point* up_point_gpu;							//骨架线采摘点上面点(计算stem斜率)
	Point* down_point_gpu;							//骨架线采摘点下面点(计算stem斜率)
	Point* left_point_gpu;                         // 骨架左端点[GPU]
	Point* right_point_gpu;                        // 骨架右端点[GPU]
	Point* auxiliary_points_gpu;					//辅助点坐标(末端执行器旋转角度相关)
	uint16_t* pick_point_depth_gpu;					//采摘点深度
	uint16_t* result_stem_mask_mean_depth_gpu;      //result_stem_mask_gpu平均深度[GPU][0-max_depth]
	uint16_t* second_dilate_mask_median_depth_gpu;    //mask_second_dilate_gpu于采摘点[5，5]范围内中值深度[GPU][0-d1]
	uint16_t* pick_point_clustering_depth_gpu;		//聚类后的采摘点深度
	uint16_t* highest_point_clustering_depth_gpu;	//聚类后的最高点深度

	AngleResult* stem_angles_gpu;					//原始深度图骨架端点水平面投影角度计算   [GPU][只有stem_state_gpu == 3才有]
	AngleResult* stem_angles_model_depth_gpu;		//深度估计深度图骨架端点水平面投影角度计算    [GPU][只有stem_state_gpu == 3才有]

	bool rotation_matrix_initialized = false;		//初始化手眼标定矩阵

	nvinfer1::IRuntime* runtime;
	nvinfer1::ICudaEngine* engine;
	nvinfer1::IExecutionContext* context;

	cudaStream_t stream;							//cuda主流  cudaStream_t是一个不透明句柄
	cudaStream_t preprocess_stream;					//预处理流
	cudaStream_t postprocess_stream;				//后处理流
	cudaStream_t dilate_thin_stream;				//膨胀细化流 
	cudaStream_t copy_stream;						//结果拷贝流[GPU->CPU]

	cudaEvent_t preprocess_done;					//预处理完成事件(用于流同步的CUDA事件)
	cudaEvent_t inference_done;						//推理完成事件(用于流同步的CUDA事件)
	cudaEvent_t postprocess_done;					//后处理完成事件(用于流同步的CUDA事件)
	cudaEvent_t copy_done;							//拷贝完成事件


	cudaGraph_t cuda_graph;							//CUDA图
	cudaGraphExec_t cuda_graph_exec;				//可执行CUDA图
	bool cuda_graph_captured;						//CUDA图是否捕获

	//用于深度统计中间缓冲区
	unsigned long long* d_stats_sum_gpu;
	unsigned int* d_stats_valid_cnt_gpu;
	unsigned int* d_stats_total_cnt_gpu;


public:
	bool is_initialized = false;					//初始化标记
	int warmup_count;								//CUDA Graph预热计数
	const int WARMUP_FRAMES = 3;					//CUDA Graph预热帧数



/****************************************************************************************************************************/
private:
	nvinfer1::IRuntime* da2_runtime;
	nvinfer1::ICudaEngine* da2_engine;
	nvinfer1::IExecutionContext* da2_context;

	// DA2 模型参数
	int da2_input_h;							  //模型输入高度 (518)
	int da2_input_w;							  //模型输入宽度 (924)
	int da2_output_h;							  //模型输出高度
	int da2_output_w;							  //模型输出宽度
	float da2_max_depth;						  //最大深度值 (5.0)

	// 模型 Tensor名称
	std::string da2_input_name;
	std::string da2_output_name;

	// 模型 CUDA缓冲区
	float* da2_input_device;					 //模型 输入缓冲区[GPU]
	float* da2_output_device;					 //模型 输出缓冲区[GPU]
	float* da2_host_input_buffer;				 //模型 输入缓冲区[CPU] (pinned memory)
	float* da2_host_output_buffer;				 //模型 输出缓冲区[CPU] (pinned memory)

	//模型深度图(resize到原图大小)
	float* da2_depth_resized_gpu;               //深度图(原图大小)[GPU] [CV_32FC1格式]

	//模型初始化和释放
	bool init_da2(const std::string& engine_path, nvinfer1::ILogger& logger);
	void free_da2_resources();

	void da2_preprocess_image(const cv::Mat& image, float* input_buffer);
	void da2_postprocess_depth(float* output_buffer, int output_h, int output_w,
		int original_h, int original_w);

public:
	bool get_result_with_depth_model(cv::Mat& rgb_image, cv::Mat& depth_image,
		DetectionResult& result,
		const rs2_intrinsics& intrinColor,
		const float eye_to_hand_matrix[4][4],
		int pick_left_or_right,
		bool use_cuda_graph = true);

};