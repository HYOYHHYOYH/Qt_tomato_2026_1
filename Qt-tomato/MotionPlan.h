#pragma once
#include <vector>
#include <iostream>


//运动规划类
class Motion_Plan
{
public:
	Motion_Plan();
	~Motion_Plan();

	std::vector<double> theta_;
	double pi, pi_bi, pi_2;
	double piper_d1, piper_d2, piper_d5, piper_d6, piper_a2, piper_a3;	//机械臂DH
	double rate;														//角度弧度转换系数
	double range;


	double vertical_approach_angle_threshold=15;                           // 垂直接近路径角度阈值[即end_tool_rotate_angle_1在0到0+该值和180-该值-180时直接使用垂直的方式靠近采摘点]
	double horizontal_approach_angle_threshold = 20;

	double horizontal_approach_dis_x = -0.20;							   // 水平(末端平行机械臂x轴)接近路径 x坐标 阈值[即采摘点位置在机械臂坐标系下x位置大于该值与小于该值逼近采摘点方向不一样]

	//double dis_y = 0.0752, dis_x = 0.0274, dis_c = 0.08;
	//double dis_y = 0.0852, dis_x = 0.0274, dis_c = 0.11, dis_v = 0.08;
	double dis_y = 0.0852, dis_x = 0.0294, dis_c = 0.11, dis_v = 0.08;

	int big_rate = 2.5;													//偏移放大倍数(远离靠近机器人侧路径规划用)
	double insert_rate = 0.8;
	double px, py, pz;													//机械臂基坐标系采摘点坐标


	std::vector<double> start_joint_;

	std::vector<double> cal(double px, double py, double pz, double theta_d);		//机械臂逆运动学求解函数，返回机械臂6个关节角度(弧度制)   参数：机械臂坐标系下采摘点、theta_d：末端执行器相对于机械臂基座坐标系 x 轴的角度

	bool cal_test(double px, double py, double pz, double theta_d);		//机械臂逆运动学求解函数，返回true或false

	//std::vector<std::vector<double>> m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1);
	std::vector<std::vector<double>> m_plan(double* pos, int robot_direction, int image_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1);
};

