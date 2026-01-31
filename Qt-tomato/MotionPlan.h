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
	double cut_dis = 0.765;												//重要参数！！！ 该值应该根据实际采收场景进行调整，即采收平面与机械臂坐标系x-y平面距离

	double angle_1 = 110.0, angle_2 = 70.0, angle_3 = 90.0;				// 末端执行器相对于机械臂基座坐标系 x 轴的角度(根据果梗)

	//double dis_y = 0.0752, dis_x = 0.0274, dis_c = 0.08;
	double dis_y = 0.0852, dis_x = 0.0274, dis_c = 0.08;

	int big_rate = 2.5;													//偏移放大倍数(远离靠近机器人侧路径规划用)
	double insert_rate = 0.8;
	double px, py, pz;													//机械臂基坐标系采摘点坐标
	int flag;

	std::vector<double> start_joint_;

	std::vector<double> cal(double px, double py, double pz, double theta_d);		//机械臂逆运动学求解函数，返回机械臂6个关节角度(弧度制)   参数：机械臂坐标系下采摘点、theta_d：末端执行器相对于机械臂基座坐标系 x 轴的角度

	bool cal_test(double px, double py, double pz, double theta_d);		//机械臂逆运动学求解函数，返回true或false

	//std::vector<std::vector<double>> m_plan(double* pos, int flag_, double end_tool_rotate_angle);
	std::vector<std::vector<double>> m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1);
};

