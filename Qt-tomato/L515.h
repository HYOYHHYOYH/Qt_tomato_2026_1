#pragma once
#include <iostream>
#include <opencv2/opencv.hpp>
#include <librealsense2/rs.hpp>
using namespace std;


struct Frame_Data
{
    cv::Mat color_image;                    // 彩色图像
    cv::Mat depth_image;                    // 深度图像
    rs2_intrinsics intrinColor;             // 彩色相机内参
    rs2_intrinsics intrinDepth;             // 深度相机内参
    std::mutex data_mutex;                  // 互斥锁
};


//定义全局常量
#define left_camera_ID "f1422449"
#define right_camera_ID  "f1150496"
#define depth_camera_width 1024                
#define depth_camera_hight 768
#define color_camera_width 1280
#define color_camera_hight 720

//右相机连接测试
int Right515ConnectTest();

//左相机连接测试
int Left515ConnectTest();

//获取深度相机的深度值比例​​，即深度图中每个单位值对应的实际物理距离（单位为米）  实际距离 = 深度图像素值 × float get_depth_scale
float get_depth_scale(rs2::device dev);
