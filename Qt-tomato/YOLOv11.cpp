#include "YOLOv11.h"

#define warmup true



YOLOv11::YOLOv11(string model_path, string depth_model_path, nvinfer1::ILogger& logger)
{
	cuda_graph = nullptr;
	cuda_graph_exec = nullptr;
	cuda_graph_captured = false;
	rotation_matrix_gpu = nullptr;

	if (model_path.find(".onnx") == string::npos)  // 加载序列化TensorRT引擎文件
	{
		init(model_path, depth_model_path, logger);
	}
	else
	{
		cout << "模型不存在" << endl;
	}
}

void YOLOv11::init_rotation_matrix(const float eye_to_hand_matrix[4][4])
{
	// 提取旋转部分（3x3矩阵）
	float rotation[9];
	for (int i = 0; i < 3; i++)
	{
		for (int j = 0; j < 3; j++)
		{
			rotation[i * 3 + j] = eye_to_hand_matrix[i][j];
		}
	}

	// 分配GPU内存并上传
	if (!rotation_matrix_gpu)
	{
		CUDA_CHECK(cudaMalloc(&rotation_matrix_gpu, 9 * sizeof(float)));
	}
	CUDA_CHECK(cudaMemcpy(rotation_matrix_gpu, rotation,
		9 * sizeof(float), cudaMemcpyHostToDevice));
}

bool YOLOv11::init_da2(const std::string& engine_path, nvinfer1::ILogger& logger)
{
	cout << "初始化DA2深度预测模块..." << endl;

	// 初始化成员变量
	da2_runtime = nullptr;
	da2_engine = nullptr;
	da2_context = nullptr;
	da2_input_device = nullptr;
	da2_output_device = nullptr;
	da2_host_input_buffer = nullptr;
	da2_host_output_buffer = nullptr;
	da2_depth_resized_gpu = nullptr;
	da2_max_depth = 5.0f;

	// 读取engine文件
	ifstream file(engine_path, ios::binary);
	if (!file.good())
	{
		cout << "无法打开DA2 engine文件: " << engine_path << endl;
		return false;
	}

	file.seekg(0, ios::end);
	size_t size = file.tellg();
	file.seekg(0, ios::beg);

	vector<char> engineData(size);
	file.read(engineData.data(), size);
	file.close();

	cout << "DA2 Engine文件大小: " << size / 1024.0 / 1024.0 << " MB" << endl;

	// 创建runtime
	da2_runtime = nvinfer1::createInferRuntime(logger);
	if (!da2_runtime)
	{
		cout << "创建DA2 runtime失败" << endl;
		return false;
	}

	// 反序列化engine
	da2_engine = da2_runtime->deserializeCudaEngine(engineData.data(), size);
	if (!da2_engine)
	{
		cout << "反序列化DA2 engine失败" << endl;
		return false;
	}

	// 创建execution context
	da2_context = da2_engine->createExecutionContext();
	if (!da2_context)
	{
		cout << "创建DA2 execution context失败" << endl;
		return false;
	}

	// 获取输入输出信息
	int32_t nbIOTensors = da2_engine->getNbIOTensors();
	for (int32_t i = 0; i < nbIOTensors; ++i)
	{
		const char* name = da2_engine->getIOTensorName(i);
		nvinfer1::Dims dims = da2_engine->getTensorShape(name);
		nvinfer1::TensorIOMode ioMode = da2_engine->getTensorIOMode(name);

		if (ioMode == nvinfer1::TensorIOMode::kINPUT)
		{
			da2_input_h = dims.d[2];
			da2_input_w = dims.d[3];
			da2_input_name = name;
			cout << "DA2输入: " << name << " [" << dims.d[1] << "x" << da2_input_h << "x" << da2_input_w << "]" << endl;
		}
		else
		{
			da2_output_h = dims.d[1];
			da2_output_w = dims.d[2];
			da2_output_name = name;
			cout << "DA2输出: " << name << " [" << da2_output_h << "x" << da2_output_w << "]" << endl;
		}
	}

	// 分配GPU缓冲区
	size_t input_size = 3 * da2_input_h * da2_input_w * sizeof(float);
	size_t output_size = da2_output_h * da2_output_w * sizeof(float);

	CUDA_CHECK(cudaMalloc(&da2_input_device, input_size));
	CUDA_CHECK(cudaMalloc(&da2_output_device, output_size));

	// 分配pinned host内存
	CUDA_CHECK(cudaMallocHost((void**)&da2_host_input_buffer, input_size));
	CUDA_CHECK(cudaMallocHost((void**)&da2_host_output_buffer, output_size));

	// 分配存储resize后深度图的GPU内存 (最大可能的原图尺寸)
	CUDA_CHECK(cudaMalloc(&da2_depth_resized_gpu, MAX_IMAGE_SIZE * sizeof(float)));

	cout << "深度模型初始化完成" << endl;
	return true;
}

void YOLOv11::init(string model_path, string depth_model_path, nvinfer1::ILogger& logger)
{
	//打开文件
	ifstream file(model_path, ios::binary);
	if (!file.good())
	{
		cout << "engine文件代开失败" << endl;
		return;
	}

	//获取文件大小（将读取指针移动到文件流末尾，再获取文件流当前时刻的指针偏移量，即获取文件大小）
	file.seekg(0, std::ios::end);
	const size_t fileSize = file.tellg();   //size_t是C 和 C++ 标准库中的一个类型定义（typedef），本质是C 和 C++ 标准库中的一个类型定义（typedef）
	file.seekg(0, std::ios::beg);

	//读取序列化的引擎文件的数据
	vector<char> engineData(fileSize);
	file.read(engineData.data(), fileSize);
	file.close();

	//创建TensorRT推理运行时(inference runtime)实例
	//createInferRuntime用于初始化和返回一个推理运行时对象。该对象用于加载、管理和执行已经反序列化的模型。返回的是一个nvinfer1::IRuntime*
	runtime = nvinfer1::createInferRuntime(logger);

	//反序列化已保存的 TensorRT 引擎数据(反序列化是指从该二进制文件恢复原始的推理引擎（ICudaEngine）)
	//生成一个 ICudaEngine 类型的引擎对象。这个引擎对象可以在 GPU 上进行推理运算。返回的是一个nvinfer1::ICudaEngine*
	engine = runtime->deserializeCudaEngine(engineData.data(), fileSize);

	//创建推理上下文（推理上下文是一个执行引擎计算的环境，它负责管理推理过程中的输入输出，以及控制模型的执行）
	//返回的是nvinfer1::IExecutionContext*指针。管理着推理过程中输入数据和输出结果，并控制模型执行的具体细节。
	context = engine->createExecutionContext();

	//获取输入的信息
	auto input_dims = engine->getTensorShape(engine->getIOTensorName(0));  //getIOTensorName(0):输入张量的名称
	input_h = input_dims.d[2];  // B,C,H,W
	input_w = input_dims.d[3];
	//cout << "模型输入尺寸:" << input_h << " * " << input_w << endl;

	//获取输出的信息
	//segment head
	auto output_dims_segment = engine->getTensorShape(engine->getIOTensorName(2));
	prob_map_channel = output_dims_segment.d[1];  // B,C,H,W
	//cout << "prob_map_channel" << ":" << prob_map_channel << endl;
	prob_map_h = output_dims_segment.d[2];
	prob_map_w = output_dims_segment.d[3];
	cout << "prob_map_h * prob_map_w" << ":" << prob_map_h << " * " << prob_map_w << endl;
	//detection head
	auto output_dims_detection = engine->getTensorShape(engine->getIOTensorName(1));  //getIOTensorName(1):输出张量的名称
	detection_attribute_size = output_dims_detection.d[2];
	//cout << "detection_attribute_size" << ":" << detection_attribute_size << endl;
	num_anchors = output_dims_detection.d[1];
	//cout << "num_anchors" << ":" << num_anchors << endl;
	num_classes = detection_attribute_size - prob_map_channel - 4;
	//cout << "num_classes" << ":" << num_classes << endl;

	//获取输入输出张量名字
	const char* input_name = engine->getIOTensorName(0);
	const char* output_name_detect = engine->getIOTensorName(1);
	const char* output_name_segment = engine->getIOTensorName(2);

	//设置模型输入缓冲区大小
	CUDA_CHECK(cudaMalloc(&gpu_buffers[0], 3 * input_h * input_w * sizeof(float)));
	//设置模型输出缓冲区大小（detect head）
	CUDA_CHECK(cudaMalloc(&gpu_buffers[1], detection_attribute_size * num_anchors * sizeof(float)));
	//设置模型输出缓冲区大小（segment head）
	CUDA_CHECK(cudaMalloc(&gpu_buffers[2], prob_map_channel * prob_map_h * prob_map_w * sizeof(float)));

	//输入输出张量显式绑定GPU内存地址
	context->setTensorAddress(input_name, gpu_buffers[0]);
	context->setTensorAddress(output_name_detect, gpu_buffers[1]);
	context->setTensorAddress(output_name_segment, gpu_buffers[2]);

	//初始化图像预处理所需的内存资源，包含分配主机端内存(CPU)(RAM中的页锁定内存)和设备端内存(GPU)
	cuda_preprocess_init(MAX_IMAGE_SIZE);

	//初始化原始图像[GPU]所需的内存资源
	CUDA_CHECK(cudaMalloc(&original_image_gpu, 3 * MAX_IMAGE_SIZE));

	//分配储存深度图[GPU]所需的内存资源
	CUDA_CHECK(cudaMalloc(&depth_image_gpu, sizeof(uint16_t) * MAX_IMAGE_SIZE));

	//初始化后处理所需的内存资源
	cuda_postprocess_init(max_detections, max_anchors_filter, prob_map_channel, prob_map_h, prob_map_w, input_h, input_w);

	//将CPU上的常量颜色表上传至GPU
	CUDA_CHECK(cudaMalloc(&color_gpu, sizeof(color_cpu)));
	CUDA_CHECK(cudaMemcpy(color_gpu, color_cpu, sizeof(color_cpu), cudaMemcpyHostToDevice));

	//分配储存Stem类别最终结果所需的内存资源
	CUDA_CHECK(cudaMalloc(&result_stem_box_gpu, max_detections * sizeof(Boxes)));
	CUDA_CHECK(cudaMalloc(&result_stem_conf_gpu, max_detections * sizeof(float)));
	CUDA_CHECK(cudaMalloc(&result_stem_class_id_gpu, max_detections * sizeof(int)));
	CUDA_CHECK(cudaMalloc(&result_stem_mask_gpu, max_detections * input_h * input_w * sizeof(float)));

	//分配储存Tomato类别最终结果所需的内存资源
	CUDA_CHECK(cudaMalloc(&result_tomato_box_gpu, max_detections * sizeof(Boxes)));
	CUDA_CHECK(cudaMalloc(&result_tomato_conf_gpu, max_detections * sizeof(float)));
	CUDA_CHECK(cudaMalloc(&result_tomato_class_id_gpu, max_detections * sizeof(int)));

	//分配储存Tomato Stem状态所需的内存资源
	CUDA_CHECK(cudaMalloc(&stem_state_gpu, max_detections * sizeof(int)));
	CUDA_CHECK(cudaMalloc(&tomato_state_gpu, max_detections * sizeof(int)));

	//分配储存stem深度有效比例所需的内存资源
	CUDA_CHECK(cudaMalloc(&stem_depth_valid_ratio_gpu, max_detections * sizeof(float)));

	//预分配深度统计中间缓冲区（按 max_detections 大小分配）
	CUDA_CHECK(cudaMalloc(&d_stats_sum_gpu, max_detections * sizeof(unsigned long long)));
	CUDA_CHECK(cudaMalloc(&d_stats_valid_cnt_gpu, max_detections * sizeof(unsigned int)));
	CUDA_CHECK(cudaMalloc(&d_stats_total_cnt_gpu, max_detections * sizeof(unsigned int)));

	//分配储存Tomato Stem匹配索引的内存资源
	CUDA_CHECK(cudaMalloc(&stem_match_tomato_gpu, max_detections * sizeof(int)));

	//分配储存Tomato Stem位置关系的内存资源
	CUDA_CHECK(cudaMalloc(&stem_direction_gpu, max_detections * sizeof(int)));

	//分配储存膨胀与细化操作所需的内存资源
	CUDA_CHECK(cudaMalloc(&mask_dilate_gpu, max_detections * input_h * input_w * sizeof(float)));
	CUDA_CHECK(cudaMalloc(&mask_second_dilate_gpu, max_detections * input_h * input_w * sizeof(float)));
	CUDA_CHECK(cudaMalloc(&mask_thin_gpu, max_detections * input_h * input_w * sizeof(float)));
	CUDA_CHECK(cudaMalloc(&del_mask_gpu, max_detections * input_h * input_w * sizeof(uint8_t)));

	//分配储存采摘点、骨架最高点、辅助点、骨架最左点、骨架最右点、计算stem斜率用最高点、计算stem斜率用最低点所需的内存资源
	CUDA_CHECK(cudaMalloc(&pick_point_gpu, max_detections * sizeof(Point)));
	CUDA_CHECK(cudaMalloc(&highest_point_gpu, max_detections * sizeof(Point)));
	CUDA_CHECK(cudaMalloc(&auxiliary_points_gpu, max_detections * sizeof(Point)));
	CUDA_CHECK(cudaMalloc(&up_point_gpu, max_detections * sizeof(Point)));
	CUDA_CHECK(cudaMalloc(&down_point_gpu, max_detections * sizeof(Point)));
	CUDA_CHECK(cudaMalloc(&left_point_gpu, max_detections * sizeof(Point)));
	CUDA_CHECK(cudaMalloc(&right_point_gpu, max_detections * sizeof(Point)));

	//分配储存stem骨架端点连线水平面投影与x轴夹角所需的内存资源[原始深度图][相机坐标系]
	CUDA_CHECK(cudaMalloc(&stem_angles_gpu, max_detections * sizeof(AngleResult)));
	//分配储存stem骨架端点连线水平面投影与x轴夹角所需的内存资源[深度估计深度图][相机坐标系]
	CUDA_CHECK(cudaMalloc(&stem_angles_model_depth_gpu, max_detections * sizeof(AngleResult)));

	//分配储存采摘点、骨架最高点聚类深度、采摘点原始深度、原始mask平均深度、采摘点于二次膨胀mask[5, 5]范围内平均深度所需的内存资源
	CUDA_CHECK(cudaMalloc(&pick_point_depth_gpu, max_detections * sizeof(uint16_t)));
	CUDA_CHECK(cudaMalloc(&pick_point_clustering_depth_gpu, max_detections * sizeof(uint16_t)));
	CUDA_CHECK(cudaMalloc(&highest_point_clustering_depth_gpu, max_detections * sizeof(uint16_t)));
	CUDA_CHECK(cudaMalloc(&result_stem_mask_mean_depth_gpu, max_detections * sizeof(uint16_t)));
	CUDA_CHECK(cudaMalloc(&second_dilate_mask_median_depth_gpu, max_detections * sizeof(uint16_t)));

	//初始化cuda流
	CUDA_CHECK(cudaStreamCreate(&stream));
	CUDA_CHECK(cudaStreamCreate(&preprocess_stream));
	CUDA_CHECK(cudaStreamCreate(&postprocess_stream));
	CUDA_CHECK(cudaStreamCreate(&dilate_thin_stream));
	CUDA_CHECK(cudaStreamCreate(&copy_stream))

		//创建CUDA事件用于流同步
		CUDA_CHECK(cudaEventCreate(&preprocess_done));
	CUDA_CHECK(cudaEventCreate(&inference_done));
	CUDA_CHECK(cudaEventCreate(&postprocess_done));
	CUDA_CHECK(cudaEventCreate(&copy_done));

	//创建匹配器
	matcher = new StemTomatoMatcher();

	//模型warmup
	if (warmup)
	{
		for (int i = 0; i < 10; i++)
		{
			this->infer();  //此时的缓冲区是未初始化的随机数据，并非没有数据
		}
		cout << "model warmup 10 times" << endl;
	}


	//初始化深度模型
	bool da2_status = init_da2(depth_model_path, logger);
	if (!da2_status)
	{
		cout << "深度模型初始化失败" << endl;
		is_initialized = false;
		return;
	}

	cout << "检测模型与深度模型初始化成功" << endl;
	warmup_count = 0;
	is_initialized = true;
}

void YOLOv11::free_da2_resources()
{
	if (da2_depth_resized_gpu)
	{
		cudaFree(da2_depth_resized_gpu);
		da2_depth_resized_gpu = nullptr;
	}

	if (da2_input_device)
	{
		cudaFree(da2_input_device);
		da2_input_device = nullptr;
	}

	if (da2_output_device)
	{
		cudaFree(da2_output_device);
		da2_output_device = nullptr;
	}

	if (da2_host_input_buffer)
	{
		cudaFreeHost(da2_host_input_buffer);
		da2_host_input_buffer = nullptr;
	}

	if (da2_host_output_buffer)
	{
		cudaFreeHost(da2_host_output_buffer);
		da2_host_output_buffer = nullptr;
	}

	if (da2_context)
	{
		delete da2_context;
		da2_context = nullptr;
	}

	if (da2_engine)
	{
		delete da2_engine;
		da2_engine = nullptr;
	}

	if (da2_runtime)
	{
		delete da2_runtime;
		da2_runtime = nullptr;
	}
}

YOLOv11::~YOLOv11()
{
	// 销毁CUDA图
	if (cuda_graph_exec)
	{
		CUDA_CHECK(cudaGraphExecDestroy(cuda_graph_exec));
		cuda_graph_exec = nullptr;
	}
	if (cuda_graph)
	{
		CUDA_CHECK(cudaGraphDestroy(cuda_graph));
		cuda_graph = nullptr;
	}

	//销毁CUDA事件
	if (preprocess_done)
	{
		CUDA_CHECK(cudaEventDestroy(preprocess_done));
		preprocess_done = nullptr;
	}
	if (inference_done)
	{
		CUDA_CHECK(cudaEventDestroy(inference_done));
		inference_done = nullptr;
	}
	if (postprocess_done)
	{
		CUDA_CHECK(cudaEventDestroy(postprocess_done));
		postprocess_done = nullptr;
	}
	if (copy_done)
	{
		CUDA_CHECK(cudaEventDestroy(copy_done));
		copy_done = nullptr;
	}

	//销毁CUDA流
	if (stream)
	{
		CUDA_CHECK(cudaStreamSynchronize(stream));
		CUDA_CHECK(cudaStreamDestroy(stream));
		stream = nullptr;
	}
	if (preprocess_stream)
	{
		CUDA_CHECK(cudaStreamSynchronize(preprocess_stream));
		CUDA_CHECK(cudaStreamDestroy(preprocess_stream));
		preprocess_stream = nullptr;
	}
	if (postprocess_stream)
	{
		CUDA_CHECK(cudaStreamSynchronize(postprocess_stream));
		CUDA_CHECK(cudaStreamDestroy(postprocess_stream));
		postprocess_stream = nullptr;
	}
	if (dilate_thin_stream)
	{
		CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));
		CUDA_CHECK(cudaStreamDestroy(dilate_thin_stream));
		dilate_thin_stream = nullptr;
	}
	if (copy_stream)
	{
		CUDA_CHECK(cudaStreamSynchronize(copy_stream));
		CUDA_CHECK(cudaStreamDestroy(copy_stream));
		copy_stream = nullptr;
	}

	// 释放模型输入输出CUDA缓冲区
	if (gpu_buffers)
	{
		for (int i = 0; i < 3; ++i)
		{
			if (gpu_buffers[i])
			{
				CUDA_CHECK(cudaFree(gpu_buffers[i]));
				gpu_buffers[i] = nullptr;
			}
		}
	}

	//释放cuda_preprocess CUDA缓冲区
	cuda_preprocess_destroy();

	//释放cuda_postprocess CUDA缓冲区
	cuda_postprocess_destroy();

	//释放原始图像CUDA缓冲区
	if (original_image_gpu)
	{
		cudaFree(original_image_gpu);
		original_image_gpu = nullptr;
	}

	//释放深度图CUDA缓冲区
	if (depth_image_gpu)
	{
		cudaFree(depth_image_gpu);
		depth_image_gpu = nullptr;
	}

	//释放颜色表CUDA缓冲区
	if (color_gpu)
	{
		cudaFree(color_gpu);
		color_gpu = nullptr;
	}

	//释放储存Stem类别结果 CUDA缓冲区
	if (result_stem_box_gpu)
	{
		CUDA_CHECK(cudaFree(result_stem_box_gpu));
		result_stem_box_gpu = nullptr;
	}
	if (result_stem_conf_gpu)
	{
		CUDA_CHECK(cudaFree(result_stem_conf_gpu));
		result_stem_conf_gpu = nullptr;
	}
	if (result_stem_class_id_gpu)
	{
		CUDA_CHECK(cudaFree(result_stem_class_id_gpu));
		result_stem_class_id_gpu = nullptr;
	}
	if (result_stem_mask_gpu)
	{
		CUDA_CHECK(cudaFree(result_stem_mask_gpu));
		result_stem_mask_gpu = nullptr;
	}

	//释放stem深度有效比例 CUDA缓冲区
	if (stem_depth_valid_ratio_gpu)
	{
		CUDA_CHECK(cudaFree(stem_depth_valid_ratio_gpu));
		stem_depth_valid_ratio_gpu = nullptr;
	}
	// 释放深度统计中间缓冲区
	if (d_stats_sum_gpu)
	{
		CUDA_CHECK(cudaFree(d_stats_sum_gpu));
		d_stats_sum_gpu = nullptr;
	}
	if (d_stats_valid_cnt_gpu)
	{
		CUDA_CHECK(cudaFree(d_stats_valid_cnt_gpu));
		d_stats_valid_cnt_gpu = nullptr;
	}
	if (d_stats_total_cnt_gpu)
	{
		CUDA_CHECK(cudaFree(d_stats_total_cnt_gpu));
		d_stats_total_cnt_gpu = nullptr;
	}

	//释放储存Tomato类别结果 CUDA缓冲区
	if (result_tomato_box_gpu)
	{
		CUDA_CHECK(cudaFree(result_tomato_box_gpu));
		result_tomato_box_gpu = nullptr;
	}
	if (result_tomato_conf_gpu)
	{
		CUDA_CHECK(cudaFree(result_tomato_conf_gpu));
		result_tomato_conf_gpu = nullptr;
	}
	if (result_tomato_class_id_gpu)
	{
		CUDA_CHECK(cudaFree(result_tomato_class_id_gpu));
		result_tomato_class_id_gpu = nullptr;
	}

	//释放储存Tomato Stem匹配索引 CUDA缓冲区
	if (stem_match_tomato_gpu)
	{
		CUDA_CHECK(cudaFree(stem_match_tomato_gpu));
		stem_match_tomato_gpu = nullptr;
	}

	//释放储存Tomato Stem状态 CUDA缓冲区
	if (stem_state_gpu)
	{
		CUDA_CHECK(cudaFree(stem_state_gpu));
		stem_state_gpu = nullptr;
	}
	if (tomato_state_gpu)
	{
		CUDA_CHECK(cudaFree(tomato_state_gpu));
		tomato_state_gpu = nullptr;
	}

	//释放储存Tomato Stem位置关系 CUDA缓冲区
	if (stem_direction_gpu)
	{
		CUDA_CHECK(cudaFree(stem_direction_gpu));
		stem_direction_gpu = nullptr;
	}

	//释放储存膨胀与细化操作 CUDA缓冲区
	if (mask_dilate_gpu)
	{
		CUDA_CHECK(cudaFree(mask_dilate_gpu));
		mask_dilate_gpu = nullptr;
	}
	if (mask_thin_gpu)
	{
		CUDA_CHECK(cudaFree(mask_thin_gpu));
		mask_thin_gpu = nullptr;
	}
	if (del_mask_gpu)
	{
		CUDA_CHECK(cudaFree(del_mask_gpu));
		del_mask_gpu = nullptr;
	}
	if (mask_second_dilate_gpu)
	{
		CUDA_CHECK(cudaFree(mask_second_dilate_gpu));
		mask_second_dilate_gpu = nullptr;
	}

	//释放储存stem端点水平投影连线与x轴夹角[原始深度图] CUDA缓冲区
	if (stem_angles_gpu)
	{
		CUDA_CHECK(cudaFree(stem_angles_gpu));
		stem_angles_gpu = nullptr;
	}
	//释放储存stem端点水平投影连线与x轴夹角[深度估计深度图] CUDA缓冲区
	if (stem_angles_model_depth_gpu)
	{
		CUDA_CHECK(cudaFree(stem_angles_model_depth_gpu));
		stem_angles_model_depth_gpu = nullptr;
	}

	//释放储存采摘点、骨架最高点、辅助点、骨架最左点、骨架最右点、计算stem斜率用最高点、计算stem斜率用最低点 CUDA缓冲区
	if (pick_point_gpu)
	{
		CUDA_CHECK(cudaFree(pick_point_gpu));
		pick_point_gpu = nullptr;
	}
	if (highest_point_gpu)
	{
		CUDA_CHECK(cudaFree(highest_point_gpu));
		highest_point_gpu = nullptr;
	}
	if (auxiliary_points_gpu)
	{
		CUDA_CHECK(cudaFree(auxiliary_points_gpu));
		auxiliary_points_gpu = nullptr;
	}
	if (up_point_gpu)
	{
		CUDA_CHECK(cudaFree(up_point_gpu));
		up_point_gpu = nullptr;
	}
	if (down_point_gpu)
	{
		CUDA_CHECK(cudaFree(down_point_gpu));
		down_point_gpu = nullptr;
	}
	if (left_point_gpu)
	{
		CUDA_CHECK(cudaFree(left_point_gpu));
		left_point_gpu = nullptr;
	}
	if (right_point_gpu)
	{
		CUDA_CHECK(cudaFree(right_point_gpu));
		right_point_gpu = nullptr;
	}


	//释放采摘点聚类深度、骨架最高点聚类深度、采摘点原始深度、原始mask平均深度、采摘点于二次膨胀mask[5,5]范围内平均深度
	if (pick_point_depth_gpu)
	{
		CUDA_CHECK(cudaFree(pick_point_depth_gpu));
		pick_point_depth_gpu = nullptr;
	}
	if (pick_point_clustering_depth_gpu)
	{
		CUDA_CHECK(cudaFree(pick_point_clustering_depth_gpu));
		pick_point_clustering_depth_gpu = nullptr;
	}
	if (highest_point_clustering_depth_gpu)
	{
		CUDA_CHECK(cudaFree(highest_point_clustering_depth_gpu));
		highest_point_clustering_depth_gpu = nullptr;
	}
	if (result_stem_mask_mean_depth_gpu)
	{
		CUDA_CHECK(cudaFree(result_stem_mask_mean_depth_gpu));
		result_stem_mask_mean_depth_gpu = nullptr;
	}
	if (second_dilate_mask_median_depth_gpu)
	{
		CUDA_CHECK(cudaFree(second_dilate_mask_median_depth_gpu));
		second_dilate_mask_median_depth_gpu = nullptr;
	}

	//释放储存手眼标定矩阵 CUDA缓冲区
	if (rotation_matrix_gpu)
	{
		cudaFree(rotation_matrix_gpu);
		rotation_matrix_gpu = nullptr;
	}

	//释放匹配器
	if (matcher)
	{
		delete matcher;
		matcher = nullptr;
	}

	// 释放TensorRT资源
	if (context)
	{
		delete context;
		context = nullptr;
	}

	if (engine)
	{
		delete engine;
		engine = nullptr;
	}

	if (runtime)
	{
		delete runtime;
		runtime = nullptr;
	}

	//释放深度模型资源
	free_da2_resources();

	// 检查CUDA错误（调试用）
	CUDA_CHECK(cudaDeviceSynchronize());

	is_initialized = false;
}

void YOLOv11::capture_cuda_graph()
{
	if (cuda_graph_captured)
	{
		cout << "CUDA Graph 已经捕获" << endl;
		return;
	}

	cout << "开始捕获CUDA Graph..." << endl;

	//确保所有流完全同步
	CUDA_CHECK(cudaStreamSynchronize(stream));
	CUDA_CHECK(cudaStreamSynchronize(preprocess_stream));
	CUDA_CHECK(cudaStreamSynchronize(postprocess_stream));
	CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));
	CUDA_CHECK(cudaDeviceSynchronize());

	//Graph捕获
	try {
		//开始捕获CUDA Graph
		CUDA_CHECK(cudaStreamBeginCapture(stream, cudaStreamCaptureModeGlobal));

		//只捕获纯推理操作（不包含事件同步）
		context->enqueueV3(stream);

		//结束捕获并实例化
		CUDA_CHECK(cudaStreamEndCapture(stream, &cuda_graph));
		CUDA_CHECK(cudaGraphInstantiate(&cuda_graph_exec, cuda_graph, nullptr, nullptr, 0));

		cuda_graph_captured = true;
		cout << "CUDA Graph 捕获完成!" << endl;
	}
	catch (const std::exception& e) {
		cout << "CUDA Graph捕获失败，将使用常规推理: " << e.what() << endl;
		cuda_graph_captured = false;
	}
}


void YOLOv11::launch_cuda_graph()
{
	if (!cuda_graph_captured)
	{
		cout << "CUDA Graph 未捕获" << endl;
		return;
	}
	CUDA_CHECK(cudaGraphLaunch(cuda_graph_exec, stream));
}


void YOLOv11::infer()
{
	// 等待预处理完成
	CUDA_CHECK(cudaStreamWaitEvent(stream, preprocess_done, 0));

	//执行推理
	context->enqueueV3(stream);

	//记录推理完成事件
	CUDA_CHECK(cudaEventRecord(inference_done, stream));
}


void YOLOv11::infer_with_graph()					//CUDA Graph推理
{
	if (!cuda_graph_captured)
	{
		cout << "CUDA Graph 未捕获，使用常规推理" << endl;
		infer();
		return;
	}
	else
	{
		//手动等待预处理完成
		CUDA_CHECK(cudaStreamWaitEvent(stream, preprocess_done, 0));

		//启动CUDA Graph（只包含推理）
		launch_cuda_graph();

		//手动记录推理完成事件
		CUDA_CHECK(cudaEventRecord(inference_done, stream));
	}
}

void YOLOv11::preprocess(cv::Mat& image, cv::Mat& depth)
{
	original_image_h = image.rows;
	original_image_w = image.cols;

	cuda_preprocess(
		image.ptr(),
		depth.ptr<uint16_t>(),
		original_image_gpu,
		depth_image_gpu,
		image.cols,
		image.rows,
		gpu_buffers[0],
		input_w,
		input_h,
		input_2_output,
		output_2_input,
		prob_map_w,
		prob_map_h,
		input_2_prob,
		prob_2_input,
		preprocess_stream);

	CUDA_CHECK(cudaEventRecord(preprocess_done, preprocess_stream));
}

int YOLOv11::getInput_w()
{
	return input_w;
}


int YOLOv11::getInput_h()
{
	return input_h;
}

int YOLOv11::get_stem_num_detections()
{
	return result_stem_num;
}


int YOLOv11::get_tomato_num_detections()
{
	return result_tomato_num;
}


void YOLOv11::postprocess()
{
	CUDA_CHECK(cudaStreamWaitEvent(postprocess_stream, inference_done, 0));

	cuda_postprocess(
		gpu_buffers[1],
		gpu_buffers[2],
		num_anchors,
		max_anchors_filter,
		num_classes,
		conf_threshold,
		nms_threshold,
		max_detections,
		prob_map_channel,
		prob_map_h,
		prob_map_w,
		input_h,
		input_w,
		original_image_h,
		original_image_w,
		output_2_input,
		input_2_prob,
		result_stem_num,
		result_tomato_num,
		result_stem_box_gpu,
		result_tomato_box_gpu,
		result_stem_conf_gpu,
		result_tomato_conf_gpu,
		result_stem_class_id_gpu,
		result_tomato_class_id_gpu,
		result_stem_mask_gpu,
		postprocess_stream);

	CUDA_CHECK(cudaEventRecord(postprocess_done, postprocess_stream));
}


void YOLOv11::perform_matching()
{
	if (result_stem_num == 0 || result_tomato_num == 0)
	{
		// 初始化为0或-1
		CUDA_CHECK(cudaMemset(stem_state_gpu, 0, result_stem_num * sizeof(int)));
		CUDA_CHECK(cudaMemset(tomato_state_gpu, 0, result_tomato_num * sizeof(int)));

		// 初始化匹配索引为-1（表示未匹配）
		std::vector<int> temp_match(result_stem_num, -1);
		CUDA_CHECK(cudaMemcpy(stem_match_tomato_gpu, temp_match.data(),
			result_stem_num * sizeof(int), cudaMemcpyHostToDevice));
		return;
	}

	// 从GPU复制到CPU
	std::vector<Boxes> stem_boxes_cpu(result_stem_num);
	std::vector<Boxes> tomato_boxes_cpu(result_tomato_num);

	CUDA_CHECK(cudaMemcpy(stem_boxes_cpu.data(), result_stem_box_gpu,
		result_stem_num * sizeof(Boxes), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(tomato_boxes_cpu.data(), result_tomato_box_gpu,
		result_tomato_num * sizeof(Boxes), cudaMemcpyDeviceToHost));

	// CPU上执行匹配
	std::vector<int> stem_state_cpu(result_stem_num);
	std::vector<int> tomato_state_cpu(result_tomato_num);
	std::vector<int> stem_match_tomato_cpu(result_stem_num);

	matcher->match(
		stem_boxes_cpu.data(),
		tomato_boxes_cpu.data(),
		result_stem_num,
		result_tomato_num,
		stem_state_cpu.data(),
		tomato_state_cpu.data(),
		stem_match_tomato_cpu.data()
	);

	// 复制回GPU
	CUDA_CHECK(cudaMemcpy(stem_state_gpu, stem_state_cpu.data(),
		result_stem_num * sizeof(int), cudaMemcpyHostToDevice));
	CUDA_CHECK(cudaMemcpy(tomato_state_gpu, tomato_state_cpu.data(),
		result_tomato_num * sizeof(int), cudaMemcpyHostToDevice));
	CUDA_CHECK(cudaMemcpy(stem_match_tomato_gpu, stem_match_tomato_cpu.data(),
		result_stem_num * sizeof(int), cudaMemcpyHostToDevice));
}


void YOLOv11::get_stem_direction()
{
	if (result_stem_num == 0 || result_tomato_num == 0)
	{
		if (result_stem_num > 0)
		{
			CUDA_CHECK(cudaMemset(stem_direction_gpu, 2, result_stem_num * sizeof(int)));
		}
		return;
	}

	// 从GPU复制数据到CPU
	std::vector<Boxes> stem_boxes_cpu(result_stem_num);
	std::vector<Boxes> tomato_boxes_cpu(result_tomato_num);
	std::vector<int> stem_state_cpu(result_stem_num);
	std::vector<int> stem_match_tomato_cpu(result_stem_num);
	std::vector<Point> pick_points_cpu(result_stem_num);
	std::vector<Point> auxiliary_points_cpu(result_stem_num);
	std::vector<Point> left_points_cpu(result_stem_num);     
	std::vector<Point> right_points_cpu(result_stem_num);    
	std::vector<int> stem_direction_cpu(result_stem_num, 2);

	CUDA_CHECK(cudaMemcpy(stem_boxes_cpu.data(), result_stem_box_gpu,
		result_stem_num * sizeof(Boxes), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(tomato_boxes_cpu.data(), result_tomato_box_gpu,
		result_tomato_num * sizeof(Boxes), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(stem_state_cpu.data(), stem_state_gpu,
		result_stem_num * sizeof(int), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(stem_match_tomato_cpu.data(), stem_match_tomato_gpu,
		result_stem_num * sizeof(int), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(pick_points_cpu.data(), pick_point_gpu,
		result_stem_num * sizeof(Point), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(auxiliary_points_cpu.data(), auxiliary_points_gpu,
		result_stem_num * sizeof(Point), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(left_points_cpu.data(), left_point_gpu,        
		result_stem_num * sizeof(Point), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(right_points_cpu.data(), right_point_gpu,     
		result_stem_num * sizeof(Point), cudaMemcpyDeviceToHost));

	// 遍历所有stem，判断朝向
	for (int i = 0; i < result_stem_num; i++)
	{
		// 只处理匹配成功且存在采摘点的stem（状态为3）
		if (stem_state_cpu[i] != 3)
		{
			stem_direction_cpu[i] = 2; // 未匹配成功
			continue;
		}

		int tomato_index = stem_match_tomato_cpu[i];
		if (tomato_index < 0 || tomato_index >= result_tomato_num)
		{
			stem_direction_cpu[i] = 2; // 匹配的tomato索引无效
			continue;
		}

		// 获取stem和tomato的边界框
		const Boxes& stem_box = stem_boxes_cpu[i];
		const Boxes& tomato_box = tomato_boxes_cpu[tomato_index];

		float stem_width = stem_box.box.z - stem_box.box.x;  // xmax - xmin
		float stem_height = stem_box.box.w - stem_box.box.y; // ymax - ymin

	//	// 条件1：stem的高是宽的stem_hw_ratio_threshold倍以上，判断为垂直生长
	//	if (stem_height >= stem_width * stem_hw_ratio_threshold)
	//	{
	//		stem_direction_cpu[i] = 0; // 垂直生长
	//		continue;
	//	}

	//	// 计算stem和tomato边界框的相对位置
	//	float stem_left_to_tomato_left = fabs(stem_box.box.x - tomato_box.box.x);
	//	float stem_right_to_tomato_right = fabs(stem_box.box.z - tomato_box.box.z);

	//	// 条件2：判断左右关系
	//	if (stem_left_to_tomato_left >= stem_right_to_tomato_right * 3.0f)
	//	{
	//		stem_direction_cpu[i] = -1; // 向左生长
	//	}
	//	else if (stem_right_to_tomato_right >= stem_left_to_tomato_left * 3.0f)
	//	{
	//		stem_direction_cpu[i] = 1; // 向右生长
	//	}
	//	else
	//	{
	//		// 条件3：使用辅助点和采摘点的连线判断
	//		Point pick_point = pick_points_cpu[i];
	//		Point auxiliary_point = auxiliary_points_cpu[i];

	//		// 检查点是否有效
	//		if (pick_point.x == -1 || pick_point.y == -1 || auxiliary_point.x == -1 || auxiliary_point.y == -1)
	//		{
	//			stem_direction_cpu[i] = 2; // 点无效，设为未匹配
	//			continue;
	//		}

	//		// 确定哪个点在左边，哪个点在右边
	//		Point left_point, right_point;
	//		if (pick_point.x <= auxiliary_point.x)
	//		{
	//			left_point = pick_point;
	//			right_point = auxiliary_point;
	//		}
	//		else
	//		{
	//			left_point = auxiliary_point;
	//			right_point = pick_point;
	//		}

	//		// 计算从左点到右点的斜率（y的变化量 / x的变化量）
	//		if (right_point.x != left_point.x)
	//		{
	//			float slope = static_cast<float>(right_point.y - left_point.y) /
	//				static_cast<float>(right_point.x - left_point.x);

	//			// 随着x增加（从左到右），如果y也增加（斜率为正），则为向右生长
	//			if (slope > 0)
	//			{
	//				stem_direction_cpu[i] = 1; // 向右生长
	//			}
	//			else
	//			{
	//				stem_direction_cpu[i] = -1; // 向左生长
	//			}
	//		}
	//		else
	//		{
	//			// 垂直线，无法判断左右
	//			stem_direction_cpu[i] = 0;
	//		}
	//	}
	//}
			// ====================================================================
		// 【条件1：stem的高是宽的stem_hw_ratio_threshold倍以上，判断为垂直生长】
		// ====================================================================
		if (stem_height >= stem_width * stem_hw_ratio_threshold)
		{
			stem_direction_cpu[i] = 0; // 垂直生长
			continue;
		}

		// ====================================================================
		// 【条件2：Box边缘距离 + 中心连线高宽比判断】
		// ====================================================================
		float stem_left_to_tomato_left = fabs(stem_box.box.x - tomato_box.box.x);
		float stem_right_to_tomato_right = fabs(stem_box.box.z - tomato_box.box.z);

		// 计算stem中心与tomato中心连线的高宽比
		float stem_center_x = (stem_box.box.x + stem_box.box.z) / 2.0f;
		float stem_center_y = (stem_box.box.y + stem_box.box.w) / 2.0f;
		float tomato_center_x = (tomato_box.box.x + tomato_box.box.z) / 2.0f;
		float tomato_center_y = (tomato_box.box.y + tomato_box.box.w) / 2.0f;

		float center_line_dx = fabs(tomato_center_x - stem_center_x);
		float center_line_dy = fabs(tomato_center_y - stem_center_y);
		float center_line_hw_ratio = (center_line_dx > 1e-6f) ? (center_line_dy / center_line_dx) : 1000.0f;

		// 判断左侧生长
		if (stem_left_to_tomato_left >= stem_right_to_tomato_right * 3.0f &&
			center_line_hw_ratio <= 2.5f)
		{
			stem_direction_cpu[i] = -1; // 向左生长
			continue;
		}

		// 判断右侧生长
		if (stem_right_to_tomato_right >= stem_left_to_tomato_left * 3.0f &&
			center_line_hw_ratio <= 2.5f)
		{
			stem_direction_cpu[i] = 1; // 向右生长
			continue;
		}

		// ====================================================================
		// 【条件3：采摘点-辅助点连线判断】
		// ====================================================================
		Point pick_point = pick_points_cpu[i];
		Point auxiliary_point = auxiliary_points_cpu[i];

		// 检查点是否有效
		if (pick_point.x == -1 || pick_point.y == -1 ||
			auxiliary_point.x == -1 || auxiliary_point.y == -1)
		{
			stem_direction_cpu[i] = 2;
			continue;
		}

		// 确定哪个点在左边，哪个点在右边
		Point left_point, right_point;
		if (pick_point.x <= auxiliary_point.x)
		{
			left_point = pick_point;
			right_point = auxiliary_point;
		}
		else
		{
			left_point = auxiliary_point;
			right_point = pick_point;
		}

		float dx_pick_aux = fabs(right_point.x - left_point.x);
		float dy_pick_aux = fabs(right_point.y - left_point.y);
		float hw_ratio_pick_aux = (dx_pick_aux > 1e-6f) ? (dy_pick_aux / dx_pick_aux) : 1000.0f;

		// 计算斜率（从左到右）
		if (right_point.x != left_point.x)
		{
			float slope = static_cast<float>(right_point.y - left_point.y) /
				static_cast<float>(right_point.x - left_point.x);

			// 斜率为正且高宽比<=4，向右生长
			if (slope > 0 && hw_ratio_pick_aux <= 4.0f)
			{
				stem_direction_cpu[i] = 1; // 向右生长
				continue;
			}
			// 斜率为负且高宽比<=4，向左生长
			else if (slope < 0 && hw_ratio_pick_aux <= 4.0f)
			{
				stem_direction_cpu[i] = -1; // 向左生长
				continue;
			}
		}

		// ====================================================================
		// 【条件4：骨架左端点-右端点连线判断】
		// ====================================================================
		Point left_skeleton_point = left_points_cpu[i];
		Point right_skeleton_point = right_points_cpu[i];

		// 检查骨架端点是否有效
		if (left_skeleton_point.x == -1 || left_skeleton_point.y == -1 ||
			right_skeleton_point.x == -1 || right_skeleton_point.y == -1)
		{
			stem_direction_cpu[i] = 2; // 【修改】点无效，直接赋值为2
			continue;
		}

		float dx_skeleton = fabs(right_skeleton_point.x - left_skeleton_point.x);
		float dy_skeleton = fabs(right_skeleton_point.y - left_skeleton_point.y);
		float hw_ratio_skeleton = (dx_skeleton > 1e-6f) ? (dy_skeleton / dx_skeleton) : 1000.0f;

		// 计算斜率（从左到右）
		if (right_skeleton_point.x != left_skeleton_point.x)
		{
			float slope = static_cast<float>(right_skeleton_point.y - left_skeleton_point.y) /
				static_cast<float>(right_skeleton_point.x - left_skeleton_point.x);

			// 斜率为正且高宽比<=4，向右生长
			if (slope > 0 && hw_ratio_skeleton <= 4.0f)
			{
				stem_direction_cpu[i] = 1; // 向右生长
				continue;
			}
			// 斜率为负且高宽比<=4，向左生长
			else if (slope < 0 && hw_ratio_skeleton <= 4.0f)
			{
				stem_direction_cpu[i] = -1; // 向左生长
				continue;
			}
		}

		// ====================================================================
		// 【条件5：所有条件都不满足，默认为中间/垂直】
		// ====================================================================
		stem_direction_cpu[i] = 0; // 无法判断左右
	}

	// 将结果复制回GPU
	CUDA_CHECK(cudaMemcpy(stem_direction_gpu, stem_direction_cpu.data(),
		result_stem_num * sizeof(int), cudaMemcpyHostToDevice));
}


void YOLOv11::stem_process()
{
	CUDA_CHECK(cudaStreamWaitEvent(dilate_thin_stream, postprocess_done, 0));

	cuda_stem_process(
		result_stem_mask_gpu,
		mask_dilate_gpu,
		mask_thin_gpu,
		del_mask_gpu,
		result_stem_box_gpu,
		result_stem_num,
		original_image_w,
		original_image_h,
		5,
		5,
		original_image_gpu,
		color_gpu,
		result_stem_class_id_gpu,
		0.5,
		depth_image_gpu,
		pick_point_depth_gpu,
		result_stem_mask_mean_depth_gpu,
		second_dilate_mask_median_depth_gpu,
		max_depth,
		pick_point_gpu,
		stem_state_gpu,
		highest_point_gpu,
		auxiliary_points_gpu,
		mask_second_dilate_gpu,
		up_point_gpu,
		down_point_gpu,
		false,
		left_point_gpu,
		right_point_gpu,
		stem_depth_valid_ratio_gpu,   
		d_stats_sum_gpu,               
		d_stats_valid_cnt_gpu,        
		d_stats_total_cnt_gpu,      
		dilate_thin_stream);
}


void YOLOv11::get_end_tool_rotate_angle(DetectionResult& result)
{
	const double PI = 3.14159265358979323846;
	const double FOUR_PI = 4.0 * PI;


	result.end_tool_rotate_angle.clear();
	result.end_tool_rotate_angle.resize(result.stem_num, FOUR_PI);  // 默认值4π

	for (int i = 0; i < result.stem_num; i++)
	{
		if (result.stem_state[i] != 3)
		{
			result.end_tool_rotate_angle[i] = FOUR_PI;  // stem_state不等于3，设为4π
			continue;
		}

		Point up_point, down_point;
		bool use_slope_points = true;

		// 检查up_points和down_points是否有效（不等于-1,-1）
		if (result.up_points[i].x != -1 && result.up_points[i].y != -1 &&
			result.down_points[i].x != -1 && result.down_points[i].y != -1)
		{
			up_point = result.up_points[i];
			down_point = result.down_points[i];
		}
		else
		{
			// 使用采摘点和辅助点，y值小的在上面（图像坐标系y轴向下）
			if (result.pick_points[i].y <= result.auxiliary_points[i].y)
			{
				up_point = result.pick_points[i];
				down_point = result.auxiliary_points[i];
			}
			else
			{
				up_point = result.auxiliary_points[i];
				down_point = result.pick_points[i];
			}

			// 检查点是否有效
			if (up_point.x == -1 || up_point.y == -1 || down_point.x == -1 || down_point.y == -1)
			{
				result.end_tool_rotate_angle[i] = FOUR_PI;
				continue;
			}
		}

		// 计算斜率角度（弧度）
		double rad = atan2(static_cast<double>(down_point.y - up_point.y),
			static_cast<double>(down_point.x - up_point.x));
		double deg = rad * 180.0 / PI;


		// 根据角度范围和stem_direction计算旋转角度
		if (deg >= 0 && deg <= 75)
		{
			if (result.stem_direction[i] == -1)
			{
				result.end_tool_rotate_angle[i] = deg + 90.0;
			}
			else if (result.stem_direction[i] == 1)
			{
				result.end_tool_rotate_angle[i] = deg - 90.0;
			}
			else if (result.stem_direction[i] == 0)
			{
				result.end_tool_rotate_angle[i] = 0.0;
			}
		}
		else if (deg >= 105 && deg <= 180)
		{
			if (result.stem_direction[i] == -1)
			{
				result.end_tool_rotate_angle[i] = deg - 90.0;
			}
			else if (result.stem_direction[i] == 1)
			{
				result.end_tool_rotate_angle[i] = -(270.0 - deg);
			}
			else if (result.stem_direction[i] == 0)
			{
				result.end_tool_rotate_angle[i] = 0.0;
			}
		}
		else if (deg > 75 && deg < 105)
		{
			result.end_tool_rotate_angle[i] = 0.0;
		}

		// 确保角度在合理范围内
		if (result.end_tool_rotate_angle[i] != FOUR_PI)
		{
			// 规范化角度到-180到180度范围
			while (result.end_tool_rotate_angle[i] > 180.0)
				result.end_tool_rotate_angle[i] -= 360.0;
			while (result.end_tool_rotate_angle[i] < -180.0)
				result.end_tool_rotate_angle[i] += 360.0;
		}
	}
}


void YOLOv11::get_end_tool_rotate_angle_1(DetectionResult& result)
{
	const double INVALID_ANGLE = 360.0;
	const int DIRECTION_LEFT = -1;
	const int DIRECTION_CENTER = 0;
	const int DIRECTION_RIGHT = 1;
	const int DIRECTION_VERTICAL = 2;      // 垂直生长（有效）
	const int DIRECTION_INVALID = 3;       // 无效/未知
	const int SOURCE_ORIGINAL = 0;
	const int SOURCE_MODEL = 1;
	const int SOURCE_INVALID = 2;

	result.end_tool_rotate_angle_1.clear();
	result.end_tool_rotate_angle_1.resize(result.stem_num, INVALID_ANGLE);

	result.end_tool_rotate_angle_1_camera.clear();
	result.end_tool_rotate_angle_1_camera.resize(result.stem_num, INVALID_ANGLE);

	result.end_tool_rotate_angle_1_camera_depth_model.clear();
	result.end_tool_rotate_angle_1_camera_depth_model.resize(result.stem_num, INVALID_ANGLE);

	result.angle_source.clear();
	result.angle_source.resize(result.stem_num, SOURCE_INVALID);

	result.robot_stem_direction.clear();
	result.robot_stem_direction.resize(result.stem_num, DIRECTION_INVALID);  // 【修改】默认为3

	if (result.stem_num == 0) return;

	std::vector<AngleResult> stem_angles_cpu(result.stem_num);
	std::vector<AngleResult> stem_angles_model_depth_cpu(result.stem_num);

	CUDA_CHECK(cudaMemcpy(stem_angles_cpu.data(), stem_angles_gpu,
		result.stem_num * sizeof(AngleResult), cudaMemcpyDeviceToHost));
	CUDA_CHECK(cudaMemcpy(stem_angles_model_depth_cpu.data(), stem_angles_model_depth_gpu,
		result.stem_num * sizeof(AngleResult), cudaMemcpyDeviceToHost));

	for (int i = 0; i < result.stem_num; i++)
	{
		if (result.stem_state[i] != 3)
		{
			result.end_tool_rotate_angle_1[i] = INVALID_ANGLE;
			result.end_tool_rotate_angle_1_camera[i] = INVALID_ANGLE;
			result.end_tool_rotate_angle_1_camera_depth_model[i] = INVALID_ANGLE;
			result.robot_stem_direction[i] = DIRECTION_INVALID;  // 【修改】
			result.angle_source[i] = SOURCE_INVALID;
			continue;
		}

		bool original_valid = stem_angles_cpu[i].valid;
		bool model_valid = stem_angles_model_depth_cpu[i].valid;

		if (!original_valid && !model_valid)
		{
			result.end_tool_rotate_angle_1[i] = INVALID_ANGLE;
			result.end_tool_rotate_angle_1_camera[i] = INVALID_ANGLE;
			result.robot_stem_direction[i] = DIRECTION_INVALID;  // 【修改】
			result.angle_source[i] = SOURCE_INVALID;
			continue;
		}

		if (end_tool_yaw_angle_camera_mode == 0)
		{
			if (original_valid)
			{
				result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_cpu[i].robot_angle_deg);
				result.robot_stem_direction[i] = stem_angles_cpu[i].robot_stem_direction;
				result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_cpu[i].angle_deg);
				result.angle_source[i] = SOURCE_ORIGINAL;
			}
			else if (model_valid)
			{
				result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_model_depth_cpu[i].robot_angle_deg);
				result.robot_stem_direction[i] = stem_angles_model_depth_cpu[i].robot_stem_direction;
				result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_model_depth_cpu[i].angle_deg);
				result.angle_source[i] = SOURCE_MODEL;
			}
		}
		else if (end_tool_yaw_angle_camera_mode == 1)
		{
			if (model_valid)
			{
				result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_model_depth_cpu[i].robot_angle_deg);
				result.robot_stem_direction[i] = stem_angles_model_depth_cpu[i].robot_stem_direction;
				result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_model_depth_cpu[i].angle_deg);
				result.angle_source[i] = SOURCE_MODEL;
			}
			else if (original_valid)
			{
				result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_cpu[i].robot_angle_deg);
				result.robot_stem_direction[i] = stem_angles_cpu[i].robot_stem_direction;
				result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_cpu[i].angle_deg);
				result.angle_source[i] = SOURCE_ORIGINAL;
			}
		}
		else if (end_tool_yaw_angle_camera_mode == 2)
		{
			// 获取当前stem的深度有效比例
			float depth_ratio = (i < result.stem_depth_valid_ratio.size()) ? result.stem_depth_valid_ratio[i] : 0.0f;

			// 根据深度有效比例决定优先级
			if (depth_ratio < depth_valid_ratio_threshold)
			{
				// 深度有效比例低，优先使用深度模型
				if (model_valid)
				{
					result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_model_depth_cpu[i].robot_angle_deg);
					result.robot_stem_direction[i] = stem_angles_model_depth_cpu[i].robot_stem_direction;
					result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_model_depth_cpu[i].angle_deg);
					result.angle_source[i] = SOURCE_MODEL;
				}
				else if (original_valid)
				{
					result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_cpu[i].robot_angle_deg);
					result.robot_stem_direction[i] = stem_angles_cpu[i].robot_stem_direction;
					result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_cpu[i].angle_deg);
					result.angle_source[i] = SOURCE_ORIGINAL;
				}
			}
			else
			{
				// 深度有效比例高，优先使用原始深度图
				if (original_valid)
				{
					result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_cpu[i].robot_angle_deg);
					result.robot_stem_direction[i] = stem_angles_cpu[i].robot_stem_direction;
					result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_cpu[i].angle_deg);
					result.angle_source[i] = SOURCE_ORIGINAL;
				}
				else if (model_valid)
				{
					result.end_tool_rotate_angle_1[i] = static_cast<double>(stem_angles_model_depth_cpu[i].robot_angle_deg);
					result.robot_stem_direction[i] = stem_angles_model_depth_cpu[i].robot_stem_direction;
					result.end_tool_rotate_angle_1_camera[i] = static_cast<double>(stem_angles_model_depth_cpu[i].angle_deg);
					result.angle_source[i] = SOURCE_MODEL;
				}
			}
		}

		if (model_valid)
		{
			result.end_tool_rotate_angle_1_camera_depth_model[i] =
				static_cast<double>(stem_angles_model_depth_cpu[i].angle_deg);
		}
		else
		{
			result.end_tool_rotate_angle_1_camera_depth_model[i] = INVALID_ANGLE;
		}
	}
}



void YOLOv11::get_pick_points_to_robotcoordinates(DetectionResult& result, const rs2_intrinsics& intrinColor, const float eye_to_hand_matrix[4][4], int mode)
{
	float img_width = static_cast<float>(original_image_w);
	float img_height = static_cast<float>(original_image_h);
	result.pickable_num = 0;
	if (result.stem_num == 0)
	{
		result.robot_pick_points.clear();
		result.pick_point_depth_real.clear();
		return;
	}


	// 始终根据当前 stem_num 调整大小，确保不会越界
	result.robot_pick_points.resize(result.stem_num, cv::Point3f(-1.0f, -1.0f, -1.0f));
	result.pick_point_depth_real.resize(result.stem_num, 10);

	// 将传入的数组转换为cv::Mat
	cv::Mat transformMatrix = cv::Mat(4, 4, CV_32FC1);
	for (int i = 0; i < 4; i++)
	{
		for (int j = 0; j < 4; j++)
		{
			transformMatrix.at<float>(i, j) = eye_to_hand_matrix[i][j];
		}
	}

	// 计算真实深度值
	for (int i = 0; i < result.stem_num; i++)
	{
		// 添加边界检查，防止访问越界
		if (i >= result.stem_state.size() ||
			i >= result.pick_point_depth.size() ||
			i >= result.second_dilate_mask_mean_depth.size())
		{
			result.pick_point_depth_real[i] = 10;
			continue;
		}

		if (result.stem_state[i] == 3)
		{
			if ((result.pick_point_depth[i] < pick_min_depth || result.pick_point_depth[i] > pick_max_depth) &&
				(result.second_dilate_mask_mean_depth[i] < pick_min_depth || result.second_dilate_mask_mean_depth[i] > pick_max_depth))
			{
				result.pick_point_depth_real[i] = 10;  // 两个深度都无效
			}
			else if ((result.pick_point_depth[i] > pick_min_depth && result.pick_point_depth[i] < pick_max_depth) &&
				(result.second_dilate_mask_mean_depth[i] > pick_min_depth && result.second_dilate_mask_mean_depth[i] < pick_max_depth))
			{
				//if (abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) < 20) // 20/4=5mm
				//{
				//	result.pick_point_depth_real[i] = (result.pick_point_depth[i] + result.second_dilate_mask_mean_depth[i]) / 2;
				//}
				//else if (abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) > 400) // 400/4=10cm
				//{
				//	result.pick_point_depth_real[i] = result.second_dilate_mask_mean_depth[i];
				//}
				//else
				//{
				//	result.pick_point_depth_real[i] = result.pick_point_depth[i];
				//}
								// 两个深度都有效，根据差值选择
				if (abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) <= 20) // 20/4=5mm
				{
					result.pick_point_depth_real[i] = (result.pick_point_depth[i] + result.second_dilate_mask_mean_depth[i]) / 2;
				}
				else if (abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) > 20 &&
					abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) <= 200) // 5mm-5cm
				{
					result.pick_point_depth_real[i] = result.pick_point_depth[i];
				}
				else if (abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) > 200 &&
					abs(result.pick_point_depth[i] - result.second_dilate_mask_mean_depth[i]) <= 600) // 5cm-15cm
				{
					result.pick_point_depth_real[i] = result.second_dilate_mask_mean_depth[i];
				}
				else // 相差15cm以上
				{
					result.pick_point_depth_real[i] = 10;
				}
			}
			else if ((result.pick_point_depth[i] > pick_max_depth || result.pick_point_depth[i] < pick_min_depth) &&
				(result.second_dilate_mask_mean_depth[i] > pick_min_depth && result.second_dilate_mask_mean_depth[i] < pick_max_depth))
			{
				result.pick_point_depth_real[i] = result.second_dilate_mask_mean_depth[i];
			}
			else if ((result.second_dilate_mask_mean_depth[i] > pick_max_depth || result.second_dilate_mask_mean_depth[i] < pick_min_depth) &&
				(result.pick_point_depth[i] > pick_min_depth && result.pick_point_depth[i] < pick_max_depth))
			{
				result.pick_point_depth_real[i] = result.pick_point_depth[i];
			}
			else
			{
				result.pick_point_depth_real[i] = 10;
			}
		}
		else
		{
			result.pick_point_depth_real[i] = 10; // 无效状态给默认值
		}
	}

	// 坐标转换：像素坐标 → 相机坐标系 → 机械臂坐标系
	for (int i = 0; i < result.stem_num; i++)
	{
		// 添加边界检查，防止访问越界
		if (i >= result.stem_state.size() ||
			i >= result.pick_points.size() ||
			i >= result.pick_point_depth_real.size())
		{
			result.robot_pick_points[i] = cv::Point3f(-1.0f, -1.0f, -1.0f);
			continue;
		}

		// 只处理状态为3且采摘点有效的stem
		if (result.stem_state[i] != 3 ||
			result.pick_points[i].x == -1 ||
			result.pick_points[i].y == -1 ||
			result.pick_point_depth_real[i] <= 10)
		{
			// 设置无效标记
			result.robot_pick_points[i] = cv::Point3f(-1.0f, -1.0f, -1.0f);
			continue;
		}

		// 1. 获取像素坐标和深度值（转换为米）
		float pixel_x = static_cast<float>(result.pick_points[i].x);
		float pixel_y = static_cast<float>(result.pick_points[i].y);
		float depth_m = result.pick_point_depth_real[i] / 4000.0f; // 转换为米

		// 2. 像素坐标 → 相机坐标系
		float pixel_uv[2] = { pixel_x, pixel_y };
		float point_camera[3];

		// 使用RealSense SDK的投影函数
		rs2_deproject_pixel_to_point(point_camera, &intrinColor, pixel_uv, depth_m);

		// 检查结果是否有效
		if (!isfinite(point_camera[0]) || !isfinite(point_camera[1]) || !isfinite(point_camera[2]))
		{
			result.robot_pick_points[i] = cv::Point3f(-1.0f, -1.0f, -1.0f);
			continue;
		}

		// 3. 构建齐次坐标（4x1矩阵）
		cv::Mat point_camera_homo = (cv::Mat_<float>(4, 1) <<
			point_camera[0],
			point_camera[1],
			point_camera[2],
			1.0f);

		// 4. 相机坐标系 → 机械臂基坐标系（使用手眼标定矩阵）
		cv::Mat point_robot_homo = transformMatrix * point_camera_homo;

		// 5. 提取机械臂坐标系下的坐标
		result.robot_pick_points[i].x = point_robot_homo.at<float>(0, 0);
		result.robot_pick_points[i].y = point_robot_homo.at<float>(1, 0);
		result.robot_pick_points[i].z = point_robot_homo.at<float>(2, 0);

		// 6. 可采摘判断与数量计数
		// 条件: (1) 深度在有效范围内  (2) 机械臂范围内(< 1m)  (3) 机械臂y坐标范围检查  (4) 采摘点不在图像边缘危险区域
		bool depth_valid = (result.pick_point_depth_real[i] > pick_min_depth &&
			result.pick_point_depth_real[i] < pick_max_depth);

		bool robot_distance_valid = (sqrt(result.robot_pick_points[i].x * result.robot_pick_points[i].x +
			result.robot_pick_points[i].y * result.robot_pick_points[i].y +
			result.robot_pick_points[i].z * result.robot_pick_points[i].z) < 1.0);

		bool robot_y_valid = (fabs(result.robot_pick_points[i].y) <= pick_robotcoordinates_y);
		bool robot_z_valid = (result.robot_pick_points[i].z >= pick_robotcoordinates_z);

		bool in_safe_image = true;
		float left_region_right = img_width * left_cut_w;
		float right_region_left = img_width * (1.0f - right_cut_w);
		float left_down_region_right = img_width * left_down_cut_w;
		float left_down_region_top = img_height * (1.0f - left_down_cut_h);
		float right_down_region_left = img_width * (1.0f - right_down_cut_w);
		float right_down_region_top = img_height * (1.0f - right_down_cut_h);
		if (pixel_x <= left_region_right)
		{
			in_safe_image = false;  // 左侧区域

		}
		else if (pixel_x >= right_region_left)
		{
			in_safe_image = false;  // 右侧区域

		}
		else if (pixel_x <= left_down_region_right && pixel_y >= left_down_region_top)
		{
			in_safe_image = false;  // 左下角区域

		}
		else if (pixel_x >= right_down_region_left && pixel_y >= right_down_region_top)
		{
			in_safe_image = false;  // 右下角区域

		}
		// ⭐⭐⭐ 底部三角形危险区域判断 ⭐⭐⭐
		else if (bottom_triangle_cut_h > 0.0f)
		{
			float triangle_top_y = img_height * (1.0f - bottom_triangle_cut_h);

			if (pixel_y >= triangle_top_y)  // 在三角形垂直范围内
			{
				float mid_x = img_width * 0.5f;
				float height_delta = img_height * bottom_triangle_cut_h;

				bool right_of_left_edge = (pixel_y - img_height) * mid_x >= -height_delta * pixel_x;
				bool left_of_right_edge = (pixel_y - img_height) * mid_x >= height_delta * (pixel_x - img_width);

				if (right_of_left_edge && left_of_right_edge)
				{
					in_safe_image = false;  // 底部三角形危险区域
				}
			}
		}

		//综合判断
		if (depth_valid && robot_distance_valid && robot_y_valid && robot_z_valid && in_safe_image)
		{
			if (mode == 0)
			{
				result.stem_state[i] = 4;
				result.pickable_num += 1;
			}
			else if (mode == 1)
			{
				if (i < result.angle_source.size() && result.angle_source[i] != 2)
				{
					if (i < result.robot_stem_direction.size() && result.robot_stem_direction[i] == 0)
					{
						if (result.robot_pick_points[i].x > -0.20)
						{
							result.stem_state[i] = 4;
							result.pickable_num += 1;
						}
					}
					else if (i < result.robot_stem_direction.size() && result.robot_stem_direction[i] == 2)
					{
						if (result.robot_pick_points[i].x > -0.20)
						{
							result.stem_state[i] = 4;
							result.pickable_num += 1;
						}

					}
					else
					{
						result.stem_state[i] = 4;
						result.pickable_num += 1;
					}
				}
			}
		}
	}
}

void YOLOv11::da2_preprocess_image(const cv::Mat& image, float* input_buffer)
{
	// Step 1: BGR to RGB
	cv::Mat rgbImage;
	cv::cvtColor(image, rgbImage, cv::COLOR_BGR2RGB);

	// Step 2: Convert to float [0, 1]
	cv::Mat floatImage;
	rgbImage.convertTo(floatImage, CV_32F, 1.0 / 255.0);

	// Step 3: Resize to DA2 input size (518x924)
	cv::Mat resizedImage;
	cv::resize(floatImage, resizedImage, cv::Size(da2_input_w, da2_input_h), 0, 0, cv::INTER_CUBIC);

	// Step 4: ImageNet normalization
	cv::Mat normalizedImage;
	cv::Scalar mean(0.485, 0.456, 0.406);
	cv::Scalar std(0.229, 0.224, 0.225);
	cv::subtract(resizedImage, mean, normalizedImage);
	cv::divide(normalizedImage, std, normalizedImage);

	// Step 5: HWC to CHW
	vector<cv::Mat> channels(3);
	cv::split(normalizedImage, channels);

	int channelSize = da2_input_h * da2_input_w;
	for (int c = 0; c < 3; ++c)
	{
		memcpy(input_buffer + c * channelSize, channels[c].data, channelSize * sizeof(float));
	}
}


void YOLOv11::da2_postprocess_depth(float* output_buffer, int output_h, int output_w, int original_h, int original_w)
{
	// 创建输出深度图的cv::Mat (在CPU上)
	cv::Mat depth(output_h, output_w, CV_32F, output_buffer);

	// Resize到原图大小 (使用CPU resize)
	cv::Mat depthResized;
	cv::resize(depth, depthResized, cv::Size(original_w, original_h), 0, 0, cv::INTER_LINEAR);

	// 确保连续内存
	if (!depthResized.isContinuous())
	{
		depthResized = depthResized.clone();
	}

	// 拷贝到GPU (使用dilate_thin_stream)
	size_t depth_size = original_h * original_w * sizeof(float);
	CUDA_CHECK(cudaMemcpyAsync(da2_depth_resized_gpu, depthResized.data,
		depth_size, cudaMemcpyHostToDevice, dilate_thin_stream));
}





bool YOLOv11::get_result(cv::Mat& rgb_image, cv::Mat& depth_image,
	DetectionResult& result,
	const rs2_intrinsics& intrinColor,
	const float eye_to_hand_matrix[4][4],
	bool use_cuda_graph)
{
	// ============================================================================
	// 1. 输入验证
	// ============================================================================
	if (!is_initialized)
	{
		cout << "检测器未初始化" << endl;
		return false;
	}

	if (rgb_image.empty() || depth_image.empty())
	{
		cout << "输入图像为空" << endl;
		return false;
	}

	if (depth_image.type() != CV_16U)
	{
		cout << "警告：深度图格式不正确，期望CV_16U，实际为" << depth_image.type() << endl;
		return false;
	}

	// ============================================================================
	// 2. 预处理阶段
	// ============================================================================
	preprocess(rgb_image, depth_image);

	// ============================================================================
	// 3. 推理阶段
	// ============================================================================
	if (use_cuda_graph)
	{
		if (warmup_count < WARMUP_FRAMES)
		{
			// CUDA Graph预热阶段
			infer();
			warmup_count++;
			cout << "CUDA Graph预热: " << warmup_count << "/" << WARMUP_FRAMES << endl;

			if (warmup_count == WARMUP_FRAMES)
			{
				cout << "开始捕获CUDA Graph..." << endl;
				cudaDeviceSynchronize();

				// 重新进行一次预处理为CUDA Graph捕获做准备
				preprocess(rgb_image, depth_image);
				capture_cuda_graph();
				cout << "CUDA Graph捕获完成!" << endl;
			}
		}
		else
		{
			// 使用CUDA Graph进行推理
			infer_with_graph();
		}
	}
	else
	{
		// 常规推理
		infer();
	}

	// ============================================================================
	// 4. 后处理阶段
	// ============================================================================
	postprocess();

	// ============================================================================
	// 5. stem-tomato匹配
	// ============================================================================
	perform_matching();

	// ============================================================================
	// 6. 膨胀、细化、采摘点定位等stem处理
	// ============================================================================
	stem_process();

	// 等待所有stem处理CUDA操作完成
	CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));

	// ============================================================================
	// 7. 计算stem方向
	// ============================================================================
	get_stem_direction();

	// ============================================================================
	// 8. 获取检测结果数量
	// ============================================================================
	result.stem_num = result_stem_num;
	result.tomato_num = result_tomato_num;
	result.pickable_num = 0;

	// ============================================================================
	// 9. 获取原始图像（同步拷贝，确保图像可用）
	// ============================================================================
	cv::cuda::GpuMat gpu_image(original_image_h, original_image_w, CV_8UC3, original_image_gpu);
	gpu_image.download(result.original_image);

	// ============================================================================
	// 10. 异步拷贝检测结果数据（GPU → CPU）
	// ============================================================================
	if (result.stem_num > 0 || result.tomato_num > 0)
	{
		// ========================================================================
		// 10.1 Stem数据拷贝
		// ========================================================================
		if (result.stem_num > 0)
		{
			// 预分配CPU内存
			result.stem_boxes.resize(result.stem_num);
			result.stem_confidences.resize(result.stem_num);
			result.stem_class_ids.resize(result.stem_num);
			result.stem_direction.resize(result.stem_num);
			result.stem_state.resize(result.stem_num);
			result.pick_points.resize(result.stem_num);
			result.auxiliary_points.resize(result.stem_num);
			result.up_points.resize(result.stem_num);
			result.down_points.resize(result.stem_num);
			result.pick_point_depth.resize(result.stem_num);
			result.second_dilate_mask_mean_depth.resize(result.stem_num);
			result.stem_depth_valid_ratio.resize(result.stem_num);

			// 启动所有异步拷贝操作（使用copy_stream）
			CUDA_CHECK(cudaMemcpyAsync(result.stem_boxes.data(), result_stem_box_gpu,
				result.stem_num * sizeof(Boxes), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.stem_confidences.data(), result_stem_conf_gpu,
				result.stem_num * sizeof(float), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.stem_class_ids.data(), result_stem_class_id_gpu,
				result.stem_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.pick_points.data(), pick_point_gpu,
				result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.auxiliary_points.data(), auxiliary_points_gpu,
				result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.up_points.data(), up_point_gpu,
				result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.down_points.data(), down_point_gpu,
				result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.stem_direction.data(), stem_direction_gpu,
				result.stem_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.stem_state.data(), stem_state_gpu,
				result.stem_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.pick_point_depth.data(), pick_point_depth_gpu,
				result.stem_num * sizeof(uint16_t), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.second_dilate_mask_mean_depth.data(),
				second_dilate_mask_median_depth_gpu,
				result.stem_num * sizeof(uint16_t), cudaMemcpyDeviceToHost, copy_stream));

			// 在异步拷贝部分添加
			CUDA_CHECK(cudaMemcpyAsync(result.stem_depth_valid_ratio.data(),
				stem_depth_valid_ratio_gpu,
				result.stem_num * sizeof(float), cudaMemcpyDeviceToHost, copy_stream));
		}

		// ========================================================================
		// 10.2 Tomato数据拷贝
		// ========================================================================
		if (result.tomato_num > 0)
		{
			// 预分配CPU内存
			result.tomato_boxes.resize(result.tomato_num);
			result.tomato_confidences.resize(result.tomato_num);
			result.tomato_class_ids.resize(result.tomato_num);
			result.tomato_state.resize(result.tomato_num);

			// 启动所有异步拷贝操作
			CUDA_CHECK(cudaMemcpyAsync(result.tomato_boxes.data(), result_tomato_box_gpu,
				result.tomato_num * sizeof(Boxes), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.tomato_confidences.data(), result_tomato_conf_gpu,
				result.tomato_num * sizeof(float), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.tomato_class_ids.data(), result_tomato_class_id_gpu,
				result.tomato_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));

			CUDA_CHECK(cudaMemcpyAsync(result.tomato_state.data(), tomato_state_gpu,
				result.tomato_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));
		}

		// ========================================================================
		// ⭐⭐⭐ 关键步骤：等待所有异步拷贝完成
		// ========================================================================
		CUDA_CHECK(cudaEventRecord(copy_done, copy_stream));
		CUDA_CHECK(cudaEventSynchronize(copy_done));




		// ========================================================================
		// 12. CPU端计算（这些操作不依赖GPU，在CPU上执行）
		// ========================================================================
		// 12.1 计算末端执行器旋转角度（Roll）
		get_end_tool_rotate_angle(result);

		// 12.2 将采摘点坐标转换到机械臂坐标系
		get_pick_points_to_robotcoordinates(result, intrinColor, eye_to_hand_matrix, 0);

	}
	else
	{
		// 没有检测到任何目标，确保vector为空
		result.stem_boxes.clear();
		result.stem_confidences.clear();
		result.stem_class_ids.clear();
		result.stem_direction.clear();
		result.stem_state.clear();
		result.pick_points.clear();
		result.auxiliary_points.clear();
		result.up_points.clear();
		result.down_points.clear();
		result.pick_point_depth.clear();
		result.second_dilate_mask_mean_depth.clear();
		result.stem_depth_valid_ratio.clear();
		result.tomato_boxes.clear();
		result.tomato_confidences.clear();
		result.tomato_class_ids.clear();
		result.tomato_state.clear();
	}

	// ============================================================================
	// 13. 返回成功
	// ============================================================================
	return true;
}



bool YOLOv11::get_result_with_depth_model(cv::Mat& rgb_image, cv::Mat& depth_image,
	DetectionResult& result,
	const rs2_intrinsics& intrinColor,
	const float eye_to_hand_matrix[4][4],
	int pick_left_or_right,
	bool use_cuda_graph)
{
	// ============================================================================
	// 1. 输入验证与初始化检查
	// ============================================================================

	if (!is_initialized)
	{
		cout << "检测器未初始化" << endl;
		return false;
	}

	if (!da2_context)
	{
		cout << "DA2未初始化，无法使用深度预测" << endl;
		return false;
	}

	if (rgb_image.empty() || depth_image.empty())
	{
		cout << "输入图像为空" << endl;
		return false;
	}

	if (depth_image.type() != CV_16U)
	{
		cout << "警告：深度图格式不正确" << endl;
		return false;
	}

	if (!rotation_matrix_initialized)
	{
		init_rotation_matrix(eye_to_hand_matrix);
		rotation_matrix_initialized = true;
	}

	// ============================================================================
	// 第一部分: YOLOv11 推理与图像处理
	// ============================================================================

	// 1. 预处理
	preprocess(rgb_image, depth_image);

	// 2. 推理 (支持 CUDA Graph)
	if (use_cuda_graph)
	{
		if (warmup_count < WARMUP_FRAMES)
		{
			infer();
			warmup_count++;
			if (warmup_count == WARMUP_FRAMES)
			{
				cudaDeviceSynchronize();
				preprocess(rgb_image, depth_image);
				capture_cuda_graph();
			}
		}
		else
		{
			infer_with_graph();
		}
	}
	else
	{
		infer();
	}

	// 3. 后处理、匹配、Stem形态学处理
	postprocess();
	perform_matching();
	cuda_stem_process(
		result_stem_mask_gpu, mask_dilate_gpu, mask_thin_gpu, del_mask_gpu,
		result_stem_box_gpu, result_stem_num, original_image_w, original_image_h,
		5, 5, original_image_gpu, color_gpu, result_stem_class_id_gpu, 0.5,
		depth_image_gpu, pick_point_depth_gpu, result_stem_mask_mean_depth_gpu,
		second_dilate_mask_median_depth_gpu, max_depth, pick_point_gpu, stem_state_gpu,
		highest_point_gpu, auxiliary_points_gpu, mask_second_dilate_gpu,
		up_point_gpu, down_point_gpu, true, left_point_gpu, right_point_gpu, stem_depth_valid_ratio_gpu,
		d_stats_sum_gpu,d_stats_valid_cnt_gpu,d_stats_total_cnt_gpu,dilate_thin_stream);

	// 等待形态学处理完成并计算方向
	CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));
	get_stem_direction();

	// 4. 计算骨架端点角度
	rs2_intrinsics intrin = intrinColor;
	cuda_compute_endpoint_angles(
		depth_image_gpu, left_point_gpu, right_point_gpu, stem_state_gpu,
		stem_direction_gpu, rotation_matrix_gpu, pick_left_or_right,
		result_stem_num, original_image_w, original_image_h,
		intrin.fx, intrin.fy, intrin.ppx, intrin.ppy,
		10, 0.01f, 2, horizontal_threshold, stem_angles_gpu,
		result_stem_mask_gpu, result_stem_box_gpu, dilate_thin_stream);

	CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));

	// ============================================================================
	// 第二部分: DA2 深度预测模型推理
	// ============================================================================

	cout << "开始DA2深度预测..." << endl;
	da2_preprocess_image(rgb_image, da2_host_input_buffer);

	CUDA_CHECK(cudaMemcpyAsync(da2_input_device, da2_host_input_buffer,
		3 * da2_input_h * da2_input_w * sizeof(float), cudaMemcpyHostToDevice, dilate_thin_stream));

	da2_context->setTensorAddress(da2_input_name.c_str(), da2_input_device);
	da2_context->setTensorAddress(da2_output_name.c_str(), da2_output_device);

	if (!da2_context->enqueueV3(dilate_thin_stream)) return false;

	CUDA_CHECK(cudaMemcpyAsync(da2_host_output_buffer, da2_output_device,
		da2_output_h * da2_output_w * sizeof(float), cudaMemcpyDeviceToHost, dilate_thin_stream));

	CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));

	da2_postprocess_depth(da2_host_output_buffer, da2_output_h, da2_output_w,
		rgb_image.rows, rgb_image.cols);

	CUDA_CHECK(cudaStreamSynchronize(dilate_thin_stream));

	// 计算模型输出斜率角度
	cuda_compute_endpoint_angles_model_depth(
		da2_depth_resized_gpu, left_point_gpu, right_point_gpu, stem_state_gpu,
		stem_direction_gpu, rotation_matrix_gpu, pick_left_or_right,
		result_stem_num, original_image_w, original_image_h,
		intrin.fx, intrin.fy, intrin.ppx, intrin.ppy,
		10, 0.01f, 2, stem_angles_model_depth_gpu,
		result_stem_mask_gpu, result_stem_box_gpu, dilate_thin_stream);

	// ============================================================================
	// 第三部分: 异步数据拷贝与同步 (核心优化点)
	// ============================================================================

	// 1. 获取基本数量
	result.stem_num = result_stem_num;
	result.tomato_num = result_tomato_num;
	result.pickable_num = 0;

	// 2. 图像下载
	cv::cuda::GpuMat gpu_image(original_image_h, original_image_w, CV_8UC3, original_image_gpu);
	gpu_image.download(result.original_image);

	if (result.stem_num > 0 || result.tomato_num > 0)
	{
		// 3. Stem 数据内存分配与异步拷贝
		if (result.stem_num > 0)
		{
			result.stem_boxes.resize(result.stem_num);
			result.stem_confidences.resize(result.stem_num);
			result.stem_class_ids.resize(result.stem_num);
			result.stem_direction.resize(result.stem_num);
			result.stem_state.resize(result.stem_num);
			result.pick_points.resize(result.stem_num);
			result.auxiliary_points.resize(result.stem_num);
			result.up_points.resize(result.stem_num);
			result.down_points.resize(result.stem_num);
			result.pick_point_depth.resize(result.stem_num);
			result.second_dilate_mask_mean_depth.resize(result.stem_num);
			result.stem_depth_valid_ratio.resize(result.stem_num);


			CUDA_CHECK(cudaMemcpyAsync(result.stem_boxes.data(), result_stem_box_gpu, result.stem_num * sizeof(Boxes), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.stem_confidences.data(), result_stem_conf_gpu, result.stem_num * sizeof(float), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.stem_class_ids.data(), result_stem_class_id_gpu, result.stem_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.pick_points.data(), pick_point_gpu, result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.auxiliary_points.data(), auxiliary_points_gpu, result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.up_points.data(), up_point_gpu, result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.down_points.data(), down_point_gpu, result.stem_num * sizeof(Point), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.stem_direction.data(), stem_direction_gpu, result.stem_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.stem_state.data(), stem_state_gpu, result.stem_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.pick_point_depth.data(), pick_point_depth_gpu, result.stem_num * sizeof(uint16_t), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.second_dilate_mask_mean_depth.data(), second_dilate_mask_median_depth_gpu, result.stem_num * sizeof(uint16_t), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.stem_depth_valid_ratio.data(),stem_depth_valid_ratio_gpu,result.stem_num * sizeof(float), cudaMemcpyDeviceToHost, copy_stream));
		}

		// 4. Tomato 数据内存分配与异步拷贝
		if (result.tomato_num > 0)
		{
			result.tomato_boxes.resize(result.tomato_num);
			result.tomato_confidences.resize(result.tomato_num);
			result.tomato_class_ids.resize(result.tomato_num);
			result.tomato_state.resize(result.tomato_num);

			CUDA_CHECK(cudaMemcpyAsync(result.tomato_boxes.data(), result_tomato_box_gpu, result.tomato_num * sizeof(Boxes), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.tomato_confidences.data(), result_tomato_conf_gpu, result.tomato_num * sizeof(float), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.tomato_class_ids.data(), result_tomato_class_id_gpu, result.tomato_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));
			CUDA_CHECK(cudaMemcpyAsync(result.tomato_state.data(), tomato_state_gpu, result.tomato_num * sizeof(int), cudaMemcpyDeviceToHost, copy_stream));
		}

		// ⭐⭐⭐ 关键点：使用 Event 同步所有异步拷贝
		CUDA_CHECK(cudaEventRecord(copy_done, copy_stream));
		CUDA_CHECK(cudaEventSynchronize(copy_done));

		// 5. CPU 端执行逻辑计算
		get_end_tool_rotate_angle(result);
		get_end_tool_rotate_angle_1(result);
		get_pick_points_to_robotcoordinates(result, intrinColor, eye_to_hand_matrix, 1);
	}
	else
	{
		// 未检测到目标，安全清空结果
		result.stem_boxes.clear();
		result.stem_state.clear();
		result.tomato_boxes.clear();
		result.robot_pick_points.clear();
		result.stem_depth_valid_ratio.clear();
	}

	return true;
}



