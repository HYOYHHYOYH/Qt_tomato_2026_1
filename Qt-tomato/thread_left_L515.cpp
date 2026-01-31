#include "thread_left_L515.h"


Frame_Data left_camera_frame_data;
volatile bool thread_left_img;


thread_left_camera::thread_left_camera(QObject* parent) : QThread(parent)
{
	left_isStop = false;
}


void thread_left_camera::stop_running()
{
	left_isStop = true;
}


void thread_left_camera::run()
{
	//声明RealSense数据管道对象
	rs2::pipeline pipe;

	//数据流配置信息
	rs2::config pipe_config;
	pipe_config.enable_device(left_camera_ID); 
	pipe_config.enable_stream(RS2_STREAM_DEPTH, depth_camera_width, depth_camera_hight, RS2_FORMAT_Z16, 30);
	pipe_config.enable_stream(RS2_STREAM_COLOR, color_camera_width, color_camera_hight, RS2_FORMAT_BGR8, 30);



	/////////////////////////////////////////////////////////////////////////////////////////////////////////////

	// 1. 启动管道（start会返回当前正在使用的设备配置）
	rs2::pipeline_profile profile = pipe.start(pipe_config);

	// 2. 从 profile 中获取传感器（这比遍历 context 快得多）
	try {
		rs2::device dev = profile.get_device();
		auto depth_sensor = dev.first<rs2::depth_sensor>();

		if (depth_sensor && depth_sensor.supports(RS2_OPTION_VISUAL_PRESET))
		{
			// 使用枚举常量，确保 100% 准确切换到短距离模式
			depth_sensor.set_option(RS2_OPTION_VISUAL_PRESET, RS2_L500_VISUAL_PRESET_SHORT_RANGE);

			// 验证设置结果
			float current_preset = depth_sensor.get_option(RS2_OPTION_VISUAL_PRESET);
			cout << "左相机已设置为 Short Range 模式 (Preset ID: " << current_preset << ")" << endl;
		}
	}
	catch (const rs2::error& e) {
		cerr << "警告：配置 L515 预设模式失败: " << e.what() << endl;
	}

	/////////////////////////////////////////////////////////////////////////////////////////////////////////////




	//深度投影彩色坐标系，使两者的像素对齐​​
	rs2::align align_to_color(RS2_STREAM_COLOR);

	//时间域滤波​​，用于减少深度图的时序噪声
	rs2::temporal_filter temp_filter(0.4, 20, 7);

	//开始传输数据流
	//rs2::pipeline_profile profile = pipe.start(pipe_config);

	//从采集到的 profile 中提取出相机的深度和彩色流
	auto depth_stream = profile.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
	auto color_stream = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();

	float depth_scale = get_depth_scale(profile.get_device());
	cout << "左相机depth_scale：" << depth_scale << endl;

	// ✅ 修改：获取内参时加锁保护
	{
		std::lock_guard<std::mutex> lock(left_camera_frame_data.data_mutex);
		left_camera_frame_data.intrinDepth = depth_stream.get_intrinsics();
		left_camera_frame_data.intrinColor = color_stream.get_intrinsics();
	}

	while (!left_isStop)
	{
		rs2::frameset data = pipe.wait_for_frames();
		data = align_to_color.process(data); 				//对齐

		rs2::frame  depth = data.get_depth_frame();
		rs2::frame  color = data.get_color_frame();
		depth = temp_filter.process(depth);

		//获取宽高
		const int depth_w = depth.as<rs2::video_frame>().get_width();
		const int depth_h = depth.as<rs2::video_frame>().get_height();
		const int color_w = color.as<rs2::video_frame>().get_width();
		const int color_h = color.as<rs2::video_frame>().get_height();

		//创建cv::Mat 储存原始深度图和彩色图
		cv::Mat depth_image(cv::Size(depth_w, depth_h), CV_16UC1, (void*)depth.get_data(), cv::Mat::AUTO_STEP);
		cv::Mat color_image(cv::Size(color_w, color_h), CV_8UC3, (void*)color.get_data(), cv::Mat::AUTO_STEP);

		// 使用 Frame_Data 自己的互斥锁，并使用 clone() 深拷贝
		{
			std::lock_guard<std::mutex> lock(left_camera_frame_data.data_mutex);
			left_camera_frame_data.color_image = color_image.clone();  // ✅ 使用clone()确保数据独立
			left_camera_frame_data.depth_image = depth_image.clone();  // ✅ 使用clone()确保数据独立
		}
	}
	pipe.stop();
}
