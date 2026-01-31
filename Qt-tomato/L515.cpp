#include "L515.h"


// 右相机连接测试
int Right515ConnectTest()
{
    cout << "初始化右相机：" << "\t";
    try
    {
        // 1、创建RealSense上下文
        rs2::context ctx;

        // 2、获取设备列表
        auto devices = ctx.query_devices();

        cout << "共发现" << devices.size() << "个相机" << " ";

        // 3、检测设备列表是否为空
        if (devices.size() == 0)
        {
            cout << "右相机初始化失败" << endl;
            return EXIT_FAILURE;
        }

        // 4、查找右相机
        bool found = false;
        for (auto&& dev : devices)
        {
            string serial = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
            if (serial == right_camera_ID)
            {
                cout << "发现右相机" << " ";
                found = true;
                rs2::pipeline pipe;
                rs2::config pipe_config;
                pipe_config.enable_device(serial);
                pipe_config.enable_stream(RS2_STREAM_DEPTH, depth_camera_width, depth_camera_hight, RS2_FORMAT_Z16, 30);
                pipe_config.enable_stream(RS2_STREAM_COLOR, color_camera_width, color_camera_hight, RS2_FORMAT_BGR8, 30);

                try {
                    rs2::pipeline_profile profile = pipe.start(pipe_config);
                    pipe.stop();
                    cout << "配置成功" << endl;
                    return EXIT_SUCCESS;
                }
                catch (const rs2::error& e)
                {
                    cerr << "配置失败: " << e.what() << std::endl;
                    return EXIT_FAILURE;
                }
            }
        }

        if (!found)
        {
            cerr << "未发现右相机" << endl;
        }
        return EXIT_FAILURE;
    }
    catch (const rs2::error& e)
    {
        cout << "RealSense 错误发生在:" << e.get_failed_function()
            << "\t函数 参数:" << e.get_failed_args()
            << "\t错误消息:" << e.what() << endl;
        return EXIT_FAILURE;
    }
}

// 左相机连接测试
int Left515ConnectTest()
{
    cout << "初始化左相机：" << "\t";
    try
    {
        // 1、创建RealSense上下文
        rs2::context ctx;

        // 2、获取设备列表
        auto devices = ctx.query_devices();

        cout << "共发现" << devices.size() << "个相机" << " ";

        // 3、检测设备列表是否为空
        if (devices.size() == 0)
        {
            cout << "左相机初始化失败" << endl;
            return EXIT_FAILURE;
        }

        // 4、查找左相机
        bool found = false;
        for (auto&& dev : devices)
        {
            string serial = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
            if (serial == left_camera_ID)
            {
                cout << "发现左相机" << " ";
                found = true;
                rs2::pipeline pipe;
                rs2::config pipe_config;
                pipe_config.enable_device(serial);
                pipe_config.enable_stream(RS2_STREAM_DEPTH, depth_camera_width, depth_camera_hight, RS2_FORMAT_Z16, 30);
                pipe_config.enable_stream(RS2_STREAM_COLOR, color_camera_width, color_camera_hight, RS2_FORMAT_BGR8, 30);

                try {
                    rs2::pipeline_profile profile = pipe.start(pipe_config);
                    pipe.stop();
                    cout << "配置成功" << endl;
                    return EXIT_SUCCESS;
                }
                catch (const rs2::error& e)
                {
                    cerr << "配置失败: " << e.what() << endl;
                    return EXIT_FAILURE;
                }
            }
        }

        if (!found)
        {
            cerr << "未发现左相机" << endl;
        }

        return EXIT_FAILURE;
    }
    catch (const rs2::error& e)
    {
        cout << "RealSense 错误发生在:" << e.get_failed_function()
            << "\t函数 参数:" << e.get_failed_args()
            << "\t错误消息:" << e.what() << endl;
        return EXIT_FAILURE;
    }
}


float get_depth_scale(rs2::device dev)
{
    //遍历设备的所有传感器​
    for (rs2::sensor& sensor : dev.query_sensors())
    {
        //检查是否为深度传感器​
        if (rs2::depth_sensor dpt = sensor.as<rs2::depth_sensor>())
        {
            return dpt.get_depth_scale();
        }
    }
    throw std::runtime_error("Device does not have a depth sensor");
}