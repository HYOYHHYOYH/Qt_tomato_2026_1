#include "MotionPlan.h"


Motion_Plan::Motion_Plan()
	: pi(3.1415926),
	pi_bi(3.1415926 / 2.0),
	pi_2(2.0 * 3.1415926),
	rate(3.1415926 / 180.0),
	range(3.1),
	piper_d1(0.1215 - 0.020),
	piper_d2(0.1215),
	piper_d5(0.1025),
	//piper_d6(0.094 + 0.175),         // 第六连杆+末端执行器长度   0.150/0.175
	piper_d6(0.094 + 0.168),         // 第六连杆+末端执行器长度   0.150/0.175
	//piper_d6(0.094 + 0.125),         // 第六连杆+末端执行器长度   0.150/0.175
	piper_a2(0.408),
	piper_a3(0.376)                  // aubo-i5 DH参数
{
	theta_.resize(6);
}


Motion_Plan::~Motion_Plan()
{
}

std::vector<double> Motion_Plan::cal(double px, double py, double pz, double theta_d)
{
	theta_d *= rate;
	pz -= piper_d1;
	double m = py - piper_d6 * sin(theta_d);
	double n = px - piper_d6 * cos(theta_d);

	double theta1 = atan2(sqrt(m * m + n * n - piper_d2 * piper_d2), piper_d2) - atan2(m, n);

	theta1 = pi_bi - theta1;
	double theta5 = theta_d - theta1;
	theta5 = pi_bi + theta5;
	double theta6 = pi;
	double e = px * cos(theta1) + py * sin(theta1) - piper_d6 * cos(theta_d - theta1);
	double f = pz - piper_d5;
	double g = (e * e + f * f - piper_a3 * piper_a3 - piper_a2 * piper_a2) / (2 * piper_a2 * piper_a3);
	double theta3 = acos(g);
	double s2 = (piper_a3 * sin(theta3) * e + (piper_a3 * cos(theta3) + piper_a2) * f) / (piper_a3 * piper_a3 + piper_a2 * piper_a2 + 2 * piper_a2 * piper_a3 * cos(theta3));
	double c2 = (e - piper_a3 * sin(theta3) * s2) / (piper_a3 * cos(theta3) + piper_a2);
	double theta2 = atan2(s2, c2) + pi;
	double theta4 = atan2(0, -1) - theta2 + theta3;
	theta_ = { theta1, theta2, theta3, theta4, theta5, 0 };
	theta_[1] += pi_bi;
	theta_[3] += pi_bi;
	for (int j = 0; j < 6; j++) {
		if (theta_[j] > range) {
			theta_[j] = theta_[j] - pi_2;
		}
		else if (theta_[j] < -range) {
			theta_[j] = theta_[j] + pi_2;
		}
	}
	return theta_;
}


bool Motion_Plan::cal_test(double px, double py, double pz, double theta_d)
{
	theta_d *= rate; //--第五连杆(与末端执行器连接的连杆)与机械臂基坐标系 x 轴夹角
	pz -= piper_d1;
	double m = py - piper_d6 * sin(theta_d);
	double n = px - piper_d6 * cos(theta_d);
	if (m * m + n * n - piper_d2 * piper_d2 <= 0) return false;
	double theta1 = atan2(sqrt(m * m + n * n - piper_d2 * piper_d2), piper_d2) - atan2(m, n);  //--atan2(y,x)=arctan(y/x)
	theta1 = pi_bi - theta1;  //-- 第一关节转角（算出来的+-表示电机转动方向）
	double theta5 = theta_d - theta1;
	theta5 = pi_bi + theta5;  //--第五关节角（采摘姿态之一）
	double theta6 = pi;
	double e = px * cos(theta1) + py * sin(theta1) - piper_d6 * cos(theta_d - theta1);
	double f = pz - piper_d5;
	double g = (e * e + f * f - piper_a3 * piper_a3 - piper_a2 * piper_a2) / (2 * piper_a2 * piper_a3);
	if (g <= -1 || g >= 1) return false;
	else return true;
	double theta3 = acos(g);
	double s2 = (piper_a3 * sin(theta3) * e + (piper_a3 * cos(theta3) + piper_a2) * f) / (piper_a3 * piper_a3 + piper_a2 * piper_a2 + 2 * piper_a2 * piper_a3 * cos(theta3));
	double c2 = (e - piper_a3 * sin(theta3) * s2) / (piper_a3 * cos(theta3) + piper_a2);
	double theta2 = atan2(s2, c2) + pi;
	double theta4 = atan2(0, -1) - theta2 + theta3;
	theta_ = { theta1, theta2, theta3, theta4, theta5, 0 };
	theta_[1] += pi_bi;
	theta_[3] += pi_bi;
	for (int j = 0; j < 6; j++)
	{
		if (theta_[j] > range)
		{
			theta_[j] = theta_[j] - pi_2;
		}
		else if (theta_[j] < -range)
		{
			theta_[j] = theta_[j] + pi_2;
		}
	}
	return true;
}



//std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
//{
//	px = pos[0], py = pos[1], pz = pos[2];
//	std::vector<std::vector<double>> pick_joint;
//	double A;
//	double roll_angle = end_tool_rotate_angle * rate;
//
//	// ========================================================================
//	// 角度限制参数
//	// ========================================================================
//	double max_robot_yaw = 174.0;  // 最大允许角度（度）
//
//	// 角度限制辅助函数
//	auto limit_angle = [&](double angle) -> double {
//		if (angle > max_robot_yaw) {
//			return max_robot_yaw;
//		}
//		else if (angle < -max_robot_yaw) {
//			return -max_robot_yaw;
//		}
//		return angle;
//	};
//
//	// 左侧采摘：py > 0
//	if (py > 0)
//	{
//		if (robot_direction == -1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				A = limit_angle(90.0 + end_tool_rotate_angle_1);
//
//				if (cal_test(px, py, pz, A) && cal_test(px + dis_x, py - dis_y, pz, A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_x, py - dis_y, pz, A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py - dis_y * 0.75, pz, A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py - dis_y * 0.5, pz, A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py - dis_y * 0.25, pz, A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
//			{
//				A = limit_angle(end_tool_rotate_angle_1 - 90.0);
//
//				if (cal_test(px, py, pz, A) && cal_test(px - dis_x * big_rate, py - dis_y * big_rate, pz, A))
//				{
//					std::vector<double> mid_joint = cal(px - dis_x * big_rate, py - dis_y * big_rate, pz, A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px - dis_x * 0.75 * big_rate, py - dis_y * 0.75 * big_rate, pz, A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px - dis_x * 0.5 * big_rate, py - dis_y * 0.5 * big_rate, pz, A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px - dis_x * 0.25 * big_rate, py - dis_y * 0.25 * big_rate, pz, A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//		}
//		else if (robot_direction == 1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				A = limit_angle(90.0 + end_tool_rotate_angle_1);
//
//				if (cal_test(px, py, pz, A) && cal_test(px + dis_x, py - dis_y, pz, A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_x, py - dis_y, pz, A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py - dis_y * 0.75, pz, A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py - dis_y * 0.5, pz, A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py - dis_y * 0.25, pz, A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
//			{
//				A = limit_angle(end_tool_rotate_angle_1 - 90.0);
//
//				if (cal_test(px, py, pz, A) && cal_test(px - dis_x, py - dis_y, pz, A))
//				{
//					std::vector<double> mid_joint = cal(px - dis_x, py - dis_y, pz, A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px - dis_x * 0.75, py - dis_y * 0.75, pz, A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px - dis_x * 0.5, py - dis_y * 0.5, pz, A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px - dis_x * 0.25, py - dis_y * 0.25, pz, A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//		}
//		else if (robot_direction == 0)
//		{
//			if (px > 0)
//			{
//				A = limit_angle(0.0);
//
//				if (cal_test(px, py, pz, A) && cal_test(px - dis_c, py, pz, A))
//				{
//					std::vector<double> mid_joint = cal(px - dis_c, py, pz, A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px - dis_c * 0.75, py, pz, A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px - dis_c * 0.5, py, pz, A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px - dis_c * 0.25, py, pz, A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//			else
//			{
//				A = limit_angle(180.0);
//
//				if (cal_test(px, py, pz, A) && cal_test(px + dis_c, py, pz, A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_c, py, pz, A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_c * 0.75, py, pz, A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_c * 0.5, py, pz, A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_c * 0.25, py, pz, A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//		}
//		else if (robot_direction == 2)
//		{
//			A = limit_angle(90.0);
//			roll_angle = 0.0;
//
//			if (cal_test(px, py, pz, A) && cal_test(px, py - dis_c, pz, A))
//			{
//				std::vector<double> mid_joint = cal(px, py - dis_c, pz, A);
//				mid_joint[5] = roll_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px, py - dis_c * 0.75, pz, A);
//				mid_joint2[5] = roll_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px, py - dis_c * 0.5, pz, A);
//				mid_joint3[5] = roll_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px, py - dis_c * 0.25, pz, A);
//				mid_joint4[5] = roll_angle;
//				pick_joint.push_back(mid_joint4);
//
//				std::vector<double> target_joint = cal(px, py, pz, A);
//				target_joint[5] = roll_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//			}
//		}
//
//		if (pick_joint.size() > 0)
//		{
//			if (pick_joint[4][0] * (45.0 / atan(1.0)) > 160.0)
//			{
//				std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//				return {};
//			}
//			if (pick_joint[4][0] * (45.0 / atan(1.0)) < -90.0)
//			{
//				std::cout << "采摘点逆解第一关节角过小：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//				return {};
//			}
//		}
//	}
//	else  // py < 0 (右侧采摘)
//	{
//		if (robot_direction == -1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				A = limit_angle(90.0 - end_tool_rotate_angle_1);
//
//				if (cal_test(px, py, pz, -A) && cal_test(px - dis_x, py + dis_y, pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px - dis_x, py + dis_y, pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px - dis_x * 0.75, py + dis_y * 0.75, pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px - dis_x * 0.5, py + dis_y * 0.5, pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px - dis_x * 0.25, py + dis_y * 0.25, pz, -A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, -A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
//			{
//				A = limit_angle(270.0 - end_tool_rotate_angle_1);
//
//				if (cal_test(px, py, pz, -A) && cal_test(px + dis_x, py + dis_y, pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_x, py + dis_y, pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py + dis_y * 0.75, pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py + dis_y * 0.5, pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py + dis_y * 0.25, pz, -A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, -A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//		}
//		else if (robot_direction == 1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				A = limit_angle(90.0 - end_tool_rotate_angle_1);
//
//				if (cal_test(px, py, pz, -A) && cal_test(px - dis_x * big_rate, py + dis_y * big_rate, pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px - dis_x * big_rate, py + dis_y * big_rate, pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px - dis_x * 0.75 * big_rate, py + dis_y * 0.75 * big_rate, pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px - dis_x * 0.5 * big_rate, py + dis_y * 0.5 * big_rate, pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px - dis_x * 0.25 * big_rate, py + dis_y * 0.25 * big_rate, pz, -A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, -A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
//			{
//				A = limit_angle(270.0 - end_tool_rotate_angle_1);
//
//				if (cal_test(px, py, pz, -A) && cal_test(px + dis_x, py + dis_y, pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_x, py + dis_y, pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py + dis_y * 0.75, pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py + dis_y * 0.5, pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py + dis_y * 0.25, pz, -A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, -A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//		}
//		else if (robot_direction == 0)
//		{
//			if (px > 0)
//			{
//				A = limit_angle(0.0);
//
//				if (cal_test(px, py, pz, -A) && cal_test(px - dis_c, py, pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px - dis_c, py, pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px - dis_c * 0.75, py, pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px - dis_c * 0.5, py, pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px - dis_c * 0.25, py, pz, -A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, -A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//			else
//			{
//				A = limit_angle(180.0);
//
//				if (cal_test(px, py, pz, -A) && cal_test(px + dis_c, py, pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_c, py, pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_c * 0.75, py, pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_c * 0.5, py, pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_c * 0.25, py, pz, -A);
//					mid_joint4[5] = roll_angle;
//					pick_joint.push_back(mid_joint4);
//
//					std::vector<double> target_joint = cal(px, py, pz, -A);
//					target_joint[5] = roll_angle;
//					pick_joint.push_back(target_joint);
//
//					pick_joint.push_back(mid_joint4);
//					pick_joint.push_back(mid_joint3);
//					pick_joint.push_back(mid_joint2);
//					pick_joint.push_back(mid_joint);
//				}
//			}
//		}
//		else if (robot_direction == 2)
//		{
//			A = limit_angle(90.0);
//			roll_angle = 0.0;
//
//			if (cal_test(px, py, pz, -A) && cal_test(px, py + dis_c, pz, -A))
//			{
//				std::vector<double> mid_joint = cal(px, py + dis_c, pz, -A);
//				mid_joint[5] = roll_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -A);
//				mid_joint2[5] = roll_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -A);
//				mid_joint3[5] = roll_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -A);
//				mid_joint4[5] = roll_angle;
//				pick_joint.push_back(mid_joint4);
//
//				std::vector<double> target_joint = cal(px, py, pz, -A);
//				target_joint[5] = roll_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//			}
//		}
//
//		if (pick_joint.size() > 0)
//		{
//			if (pick_joint[4][0] * (45.0 / atan(1.0)) < -140.0)
//			{
//				std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//				return {};
//			}
//			if (pick_joint[4][0] * (45.0 / atan(1.0)) > 90.0)
//			{
//				std::cout << "采摘点逆解第一关节角过小：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//				return {};
//			}
//		}
//	}
//
//	// ========================================================================
//	// 构建完整轨迹
//	// ========================================================================
//	if (pick_joint.size() == 0)
//	{
//		return {};
//	}
//
//	std::vector<std::vector<double>> exe_joint;
//	std::vector<std::vector<double>> out_joint;
//
//	double start_pos[4] = { 0.550, 0.0, 0.295, 0.0 };
//	double joint2_shrink_pos[4] = { 0.360, 0.0, 0.42, 20.0 };
//
//	std::vector<double> start_joint = cal(start_pos[0], start_pos[1], start_pos[2], start_pos[3]);
//	std::vector<double> joint2_shrink = cal(joint2_shrink_pos[0], joint2_shrink_pos[1], joint2_shrink_pos[2], joint2_shrink_pos[3]);
//
//	start_joint_ = start_joint;
//	exe_joint.push_back(start_joint);
//	exe_joint.push_back(joint2_shrink);
//
//	// 角度连续性处理 - 确保最短路径旋转
//	std::vector<double> reference = joint2_shrink;
//	for (auto& target_joint : pick_joint)
//	{
//		for (int j = 0; j < 6; j++)
//		{
//			double diff = target_joint[j] - reference[j];
//
//			// 规范化到最短路径 [-π, π]
//			while (diff > pi) {
//				target_joint[j] -= pi_2;
//				diff -= pi_2;
//			}
//			while (diff < -pi) {
//				target_joint[j] += pi_2;
//				diff += pi_2;
//			}
//		}
//		reference = target_joint;  // 更新参考点（重要！）
//	}
//
//	//// 调试输出
//	//std::cout << "=== 角度连续性检查 ===" << std::endl;
//	//std::cout << "收缩位置 J1: " << joint2_shrink[0] * 180.0 / pi << "°" << std::endl;
//	//std::cout << "采摘位置 J1: " << pick_joint[4][0] * 180.0 / pi << "°" << std::endl;
//	//std::cout << "角度差 J1: " << (pick_joint[4][0] - joint2_shrink[0]) * 180.0 / pi << "°" << std::endl;
//	//std::cout << "收缩位置 J5: " << joint2_shrink[4] * 180.0 / pi << "°" << std::endl;
//	//std::cout << "采摘位置 J5: " << pick_joint[4][4] * 180.0 / pi << "°" << std::endl;
//	//std::cout << "角度差 J5: " << (pick_joint[4][4] - joint2_shrink[4]) * 180.0 / pi << "°" << std::endl;
//	//std::cout << "收缩位置 J6: " << joint2_shrink[5] * 180.0 / pi << "°" << std::endl;
//	//std::cout << "采摘位置 J6: " << pick_joint[4][5] * 180.0 / pi << "°" << std::endl;
//	//std::cout << "角度差 J6: " << (pick_joint[4][5] - joint2_shrink[5]) * 180.0 / pi << "°" << std::endl;
//	//std::cout << "=======================" << std::endl;
//
//	// 原有的过渡点逻辑
//	std::vector<double> path_joint = joint2_shrink;
//	path_joint[0] = path_joint[0] + (pick_joint.back()[0] - path_joint[0]) * insert_rate;
//	path_joint[4] = path_joint[4] + (pick_joint.back()[4] - path_joint[4]) * insert_rate;
//	path_joint[5] = pick_joint.back()[5];
//	out_joint.push_back(path_joint);
//
//	for (std::vector<double>& one : out_joint)
//	{
//		exe_joint.push_back(one);
//	}
//	for (std::vector<double>& one : pick_joint)
//	{
//		exe_joint.push_back(one);
//	}
//	for (int i = out_joint.size() - 1; i >= 0; i--)
//	{
//		exe_joint.push_back(out_joint[i]);
//	}
//	exe_joint.push_back(joint2_shrink);
//	exe_joint.push_back(start_joint);
//
//	std::cout << "采摘点处关节角(deg)：" << std::endl;
//	for (int i = 0; i < 6; i++)
//	{
//		std::cout << pick_joint[4][i] * 180.0 / pi << " ";
//	}
//	std::cout << std::endl;
//
//	return exe_joint;  // 轨迹点总数：15个（保持不变）
//}



//注意：py > 0与py < 0情况非对称，还未将py<0情况修改
//std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, int image_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
{
	px = pos[0], py = pos[1], pz = pos[2];
	std::vector<std::vector<double>> pick_joint;
	double A;
	double roll_angle = end_tool_rotate_angle * rate;

	// ========================================================================
	// 角度限制参数
	// ========================================================================
	double max_robot_yaw = 174.0;  // 最大允许角度（度）

	// 角度限制辅助函数
	auto limit_angle = [&](double angle) -> double {
		if (angle > max_robot_yaw) {
			return max_robot_yaw;
		}
		else if (angle < -max_robot_yaw) {
			return -max_robot_yaw;
		}
		return angle;
	};

	// ========================================================================
	// 左侧采摘：py > 0
	// ========================================================================
	if (py > 0)
	{
		// robot_direction == -1 (向左生长)
		if (robot_direction == -1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
			{
				// 判断是否接近0度（±15度范围内）
				bool near_zero = (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= vertical_approach_angle_threshold);
				bool near_big_rate = ((image_direction == -1 || image_direction == 0) && end_tool_rotate_angle_1 >= (90.0 - horizontal_approach_angle_threshold) && end_tool_rotate_angle_1 <= (90.0 + horizontal_approach_angle_threshold));

				if (near_zero)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, A) && cal_test(px, py - dis_c, pz, A))
					{
						std::vector<double> mid_joint = cal(px, py - dis_c, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py - dis_c * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py - dis_c * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py - dis_c * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else if (near_big_rate)  // 使用 big_rate
				{
					A = limit_angle(90.0 + end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, A) && cal_test(px + dis_x * big_rate, py - dis_y * big_rate, pz, A))
					{
						std::vector<double> mid_joint = cal(px + dis_x * big_rate, py - dis_y * big_rate, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px + dis_x * 0.75 * big_rate, py - dis_y * 0.75 * big_rate, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px + dis_x * 0.5 * big_rate, py - dis_y * 0.5 * big_rate, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px + dis_x * 0.25 * big_rate, py - dis_y * 0.25 * big_rate, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else  // 原有斜向路径
				{
					A = limit_angle(90.0 + end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, A) && cal_test(px + dis_x, py - dis_y, pz, A))
					{
						std::vector<double> mid_joint = cal(px + dis_x, py - dis_y, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py - dis_y * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py - dis_y * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py - dis_y * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
			{
				bool near_180 = (end_tool_rotate_angle_1 >= (180.0 - vertical_approach_angle_threshold) && end_tool_rotate_angle_1 <= 180.0);
				if (near_180)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, A) && cal_test(px, py - dis_c, pz, A))
					{
						std::vector<double> mid_joint = cal(px, py - dis_c, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py - dis_c * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py - dis_c * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py - dis_c * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else  // 原有斜向路径
				{
					A = limit_angle(end_tool_rotate_angle_1 - 90.0);

					if (cal_test(px, py, pz, A) && cal_test(px - dis_x * big_rate, py - dis_y * big_rate, pz, A))
					{
						std::vector<double> mid_joint = cal(px - dis_x * big_rate, py - dis_y * big_rate, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px - dis_x * 0.75 * big_rate, py - dis_y * 0.75 * big_rate, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px - dis_x * 0.5 * big_rate, py - dis_y * 0.5 * big_rate, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px - dis_x * 0.25 * big_rate, py - dis_y * 0.25 * big_rate, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
		}
		// ====================================================================
		// robot_direction == 1 (向右生长)
		// ====================================================================
		else if (robot_direction == 1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
			{
				bool near_zero = (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= vertical_approach_angle_threshold);
				bool near_big_rate = ((image_direction == -1 || image_direction == 0) && end_tool_rotate_angle_1 >= (90.0 - horizontal_approach_angle_threshold) && end_tool_rotate_angle_1 <= (90.0 + horizontal_approach_angle_threshold));
				if (near_zero)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, A) && cal_test(px, py - dis_v, pz, A))
					{
						std::vector<double> mid_joint = cal(px, py - dis_v, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py - dis_v * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py - dis_v * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py - dis_v * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else if (near_big_rate)  // ⭐ 新增分支：需要使用 big_rate
				{
					A = limit_angle(90.0 + end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, A) && cal_test(px + dis_x * big_rate, py - dis_y * big_rate, pz, A))
					{
						std::vector<double> mid_joint = cal(px + dis_x * big_rate, py - dis_y * big_rate, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px + dis_x * 0.75 * big_rate, py - dis_y * 0.75 * big_rate, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px + dis_x * 0.5 * big_rate, py - dis_y * 0.5 * big_rate, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px + dis_x * 0.25 * big_rate, py - dis_y * 0.25 * big_rate, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else
				{
					A = limit_angle(90.0 + end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, A) && cal_test(px + dis_x, py - dis_y, pz, A))
					{
						std::vector<double> mid_joint = cal(px + dis_x, py - dis_y, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py - dis_y * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py - dis_y * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py - dis_y * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
			{
				bool near_180 = (end_tool_rotate_angle_1 >= (180.0 - vertical_approach_angle_threshold) && end_tool_rotate_angle_1 <= 180.0);
				if (near_180)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, A) && cal_test(px, py - dis_v, pz, A))
					{
						std::vector<double> mid_joint = cal(px, py - dis_v, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py - dis_v * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py - dis_v * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py - dis_v * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else
				{
					A = limit_angle(end_tool_rotate_angle_1 - 90.0);

					if (cal_test(px, py, pz, A) && cal_test(px - dis_x, py - dis_y, pz, A))
					{
						std::vector<double> mid_joint = cal(px - dis_x, py - dis_y, pz, A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px - dis_x * 0.75, py - dis_y * 0.75, pz, A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px - dis_x * 0.5, py - dis_y * 0.5, pz, A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px - dis_x * 0.25, py - dis_y * 0.25, pz, A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
		}
		else if (robot_direction == 0)  //stem中2个端点在机械臂水平面投影线接近垂直机械臂y轴
		{
			if (px > horizontal_approach_dis_x)
			{
				A = limit_angle(20.0);

				if (cal_test(px, py, pz, A) && cal_test(px - dis_c, py - dis_c, pz, A))
				{
					std::vector<double> mid_joint = cal(px - dis_c, py - dis_c, pz, A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px - dis_c * 0.75, py - dis_c * 0.75, pz, A);
					mid_joint2[5] = roll_angle;
					pick_joint.push_back(mid_joint2);

					std::vector<double> mid_joint3 = cal(px - dis_c * 0.5, py - dis_c * 0.5, pz, A);
					mid_joint3[5] = roll_angle;
					pick_joint.push_back(mid_joint3);

					std::vector<double> mid_joint4 = cal(px - dis_c * 0.25 - dis_c * 0.25, py, pz, A);
					mid_joint4[5] = roll_angle;
					pick_joint.push_back(mid_joint4);

					std::vector<double> target_joint = cal(px, py, pz, A);
					target_joint[5] = roll_angle;
					pick_joint.push_back(target_joint);

					pick_joint.push_back(mid_joint4);
					pick_joint.push_back(mid_joint3);
					pick_joint.push_back(mid_joint2);
					pick_joint.push_back(mid_joint);
				}
			}
			else
			{
				A = limit_angle(160.0);

				if (cal_test(px, py, pz, A) && cal_test(px + dis_c, py - dis_c, pz, A))
				{
					std::vector<double> mid_joint = cal(px + dis_c, py - dis_c, pz, A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px + dis_c * 0.75, py - dis_c * 0.5, pz, A);
					mid_joint2[5] = roll_angle;
					pick_joint.push_back(mid_joint2);

					std::vector<double> mid_joint3 = cal(px + dis_c * 0.5, py, pz, A);
					mid_joint3[5] = roll_angle;
					pick_joint.push_back(mid_joint3);

					std::vector<double> mid_joint4 = cal(px + dis_c * 0.25, py, pz, A);
					mid_joint4[5] = roll_angle;
					pick_joint.push_back(mid_joint4);

					std::vector<double> target_joint = cal(px, py, pz, A);
					target_joint[5] = roll_angle;
					pick_joint.push_back(target_joint);

					pick_joint.push_back(mid_joint4);
					pick_joint.push_back(mid_joint3);
					pick_joint.push_back(mid_joint2);
					pick_joint.push_back(mid_joint);
				}
			}
		}
		else if (robot_direction == 2)
		{
			A = limit_angle(90.0);
			roll_angle = 0.0;

			if (cal_test(px, py, pz, A) && cal_test(px, py - dis_v, pz, A))
			{
				std::vector<double> mid_joint = cal(px, py - dis_v, pz, A);
				mid_joint[5] = roll_angle;
				pick_joint.push_back(mid_joint);

				std::vector<double> mid_joint2 = cal(px, py - dis_v * 0.75, pz, A);
				mid_joint2[5] = roll_angle;
				pick_joint.push_back(mid_joint2);

				std::vector<double> mid_joint3 = cal(px, py - dis_v * 0.5, pz, A);
				mid_joint3[5] = roll_angle;
				pick_joint.push_back(mid_joint3);

				std::vector<double> mid_joint4 = cal(px, py - dis_v * 0.25, pz, A);
				mid_joint4[5] = roll_angle;
				pick_joint.push_back(mid_joint4);

				std::vector<double> target_joint = cal(px, py, pz, A);
				target_joint[5] = roll_angle;
				pick_joint.push_back(target_joint);

				pick_joint.push_back(mid_joint4);
				pick_joint.push_back(mid_joint3);
				pick_joint.push_back(mid_joint2);
				pick_joint.push_back(mid_joint);
			}
		}

	}
	// ========================================================================
	// 右侧采摘：py < 0 (镜像逻辑)
	// ========================================================================
	else  // py < 0
	{
		if (robot_direction == -1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
			{
				bool near_zero = (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= vertical_approach_angle_threshold);

				if (near_zero)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, -A) && cal_test(px, py + dis_c, pz, -A))
					{
						std::vector<double> mid_joint = cal(px, py + dis_c, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else
				{
					A = limit_angle(90.0 - end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, -A) && cal_test(px - dis_x, py + dis_y, pz, -A))
					{
						std::vector<double> mid_joint = cal(px - dis_x, py + dis_y, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px - dis_x * 0.75, py + dis_y * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px - dis_x * 0.5, py + dis_y * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px - dis_x * 0.25, py + dis_y * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
			{
				bool near_180 = (end_tool_rotate_angle_1 >= (180.0 - vertical_approach_angle_threshold) && end_tool_rotate_angle_1 <= 180.0);

				if (near_180)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, -A) && cal_test(px, py + dis_c, pz, -A))
					{
						std::vector<double> mid_joint = cal(px, py + dis_c, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else
				{
					A = limit_angle(270.0 - end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, -A) && cal_test(px + dis_x, py + dis_y, pz, -A))
					{
						std::vector<double> mid_joint = cal(px + dis_x, py + dis_y, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py + dis_y * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py + dis_y * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py + dis_y * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
		}
		else if (robot_direction == 1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
			{
				bool near_zero = (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= vertical_approach_angle_threshold);

				if (near_zero)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, -A) && cal_test(px, py + dis_c, pz, -A))
					{
						std::vector<double> mid_joint = cal(px, py + dis_c, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else
				{
					A = limit_angle(90.0 - end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, -A) && cal_test(px - dis_x * big_rate, py + dis_y * big_rate, pz, -A))
					{
						std::vector<double> mid_joint = cal(px - dis_x * big_rate, py + dis_y * big_rate, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px - dis_x * 0.75 * big_rate, py + dis_y * 0.75 * big_rate, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px - dis_x * 0.5 * big_rate, py + dis_y * 0.5 * big_rate, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px - dis_x * 0.25 * big_rate, py + dis_y * 0.25 * big_rate, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
			{
				bool near_180 = (end_tool_rotate_angle_1 >= (180.0 - vertical_approach_angle_threshold) && end_tool_rotate_angle_1 <= 180.0);

				if (near_180)
				{
					// 使用垂直接近路径
					A = limit_angle(90.0);

					if (cal_test(px, py, pz, -A) && cal_test(px, py + dis_c, pz, -A))
					{
						std::vector<double> mid_joint = cal(px, py + dis_c, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
				else
				{
					A = limit_angle(270.0 - end_tool_rotate_angle_1);

					if (cal_test(px, py, pz, -A) && cal_test(px + dis_x, py + dis_y, pz, -A))
					{
						std::vector<double> mid_joint = cal(px + dis_x, py + dis_y, pz, -A);
						mid_joint[5] = roll_angle;
						pick_joint.push_back(mid_joint);

						std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py + dis_y * 0.75, pz, -A);
						mid_joint2[5] = roll_angle;
						pick_joint.push_back(mid_joint2);

						std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py + dis_y * 0.5, pz, -A);
						mid_joint3[5] = roll_angle;
						pick_joint.push_back(mid_joint3);

						std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py + dis_y * 0.25, pz, -A);
						mid_joint4[5] = roll_angle;
						pick_joint.push_back(mid_joint4);

						std::vector<double> target_joint = cal(px, py, pz, -A);
						target_joint[5] = roll_angle;
						pick_joint.push_back(target_joint);

						pick_joint.push_back(mid_joint4);
						pick_joint.push_back(mid_joint3);
						pick_joint.push_back(mid_joint2);
						pick_joint.push_back(mid_joint);
					}
				}
			}
		}
		else if (robot_direction == 0)
		{
			if (px > horizontal_approach_dis_x)
			{
				A = limit_angle(20.0);

				if (cal_test(px, py, pz, -A) && cal_test(px - dis_c, py, pz, -A))
				{
					std::vector<double> mid_joint = cal(px - dis_c, py + dis_c, pz, -A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px - dis_c * 0.75, py + dis_c * 0.5, pz, -A);
					mid_joint2[5] = roll_angle;
					pick_joint.push_back(mid_joint2);

					std::vector<double> mid_joint3 = cal(px - dis_c * 0.5, py, pz, -A);
					mid_joint3[5] = roll_angle;
					pick_joint.push_back(mid_joint3);

					std::vector<double> mid_joint4 = cal(px - dis_c * 0.25, py, pz, -A);
					mid_joint4[5] = roll_angle;
					pick_joint.push_back(mid_joint4);

					std::vector<double> target_joint = cal(px, py, pz, -A);
					target_joint[5] = roll_angle;
					pick_joint.push_back(target_joint);

					pick_joint.push_back(mid_joint4);
					pick_joint.push_back(mid_joint3);
					pick_joint.push_back(mid_joint2);
					pick_joint.push_back(mid_joint);
				}
			}
			else
			{
				A = limit_angle(180.0);

				if (cal_test(px, py, pz, -A) && cal_test(px + dis_c, py + dis_c, pz, -A))
				{
					std::vector<double> mid_joint = cal(px + dis_c, py + dis_c, pz, -A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px + dis_c * 0.75, py + dis_c * 0.5, pz, -A);
					mid_joint2[5] = roll_angle;
					pick_joint.push_back(mid_joint2);

					std::vector<double> mid_joint3 = cal(px + dis_c * 0.5, py, pz, -A);
					mid_joint3[5] = roll_angle;
					pick_joint.push_back(mid_joint3);

					std::vector<double> mid_joint4 = cal(px + dis_c * 0.25, py, pz, -A);
					mid_joint4[5] = roll_angle;
					pick_joint.push_back(mid_joint4);

					std::vector<double> target_joint = cal(px, py, pz, -A);
					target_joint[5] = roll_angle;
					pick_joint.push_back(target_joint);

					pick_joint.push_back(mid_joint4);
					pick_joint.push_back(mid_joint3);
					pick_joint.push_back(mid_joint2);
					pick_joint.push_back(mid_joint);
				}
			}
		}
		else if (robot_direction == 2)
		{
			A = limit_angle(90.0);
			roll_angle = 0.0;

			if (cal_test(px, py, pz, -A) && cal_test(px, py + dis_c, pz, -A))
			{
				std::vector<double> mid_joint = cal(px, py + dis_c, pz, -A);
				mid_joint[5] = roll_angle;
				pick_joint.push_back(mid_joint);

				std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -A);
				mid_joint2[5] = roll_angle;
				pick_joint.push_back(mid_joint2);

				std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -A);
				mid_joint3[5] = roll_angle;
				pick_joint.push_back(mid_joint3);

				std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -A);
				mid_joint4[5] = roll_angle;
				pick_joint.push_back(mid_joint4);

				std::vector<double> target_joint = cal(px, py, pz, -A);
				target_joint[5] = roll_angle;
				pick_joint.push_back(target_joint);

				pick_joint.push_back(mid_joint4);
				pick_joint.push_back(mid_joint3);
				pick_joint.push_back(mid_joint2);
				pick_joint.push_back(mid_joint);
			}
		}
	}

	// ========================================================================
	// 构建完整轨迹
	// ========================================================================
	if (pick_joint.size() == 0)
	{
		return {};
	}

	std::vector<std::vector<double>> exe_joint;
	std::vector<std::vector<double>> out_joint;

	double start_pos[4] = { 0.550, 0.0, 0.295, 0.0 };
	double joint2_shrink_pos[4] = { 0.360, 0.0, 0.42, 20.0 };

	std::vector<double> start_joint = cal(start_pos[0], start_pos[1], start_pos[2], start_pos[3]);
	std::vector<double> joint2_shrink = cal(joint2_shrink_pos[0], joint2_shrink_pos[1], joint2_shrink_pos[2], joint2_shrink_pos[3]);

	start_joint_ = start_joint;
	exe_joint.push_back(start_joint);
	exe_joint.push_back(joint2_shrink);

	// 角度连续性处理
	std::vector<double> reference = joint2_shrink;
	for (auto& target_joint : pick_joint)
	{
		for (int j = 0; j < 6; j++)
		{
			double diff = target_joint[j] - reference[j];
			while (diff > pi) {
				target_joint[j] -= pi_2;
				diff -= pi_2;
			}
			while (diff < -pi) {
				target_joint[j] += pi_2;
				diff += pi_2;
			}
		}
		reference = target_joint;
	}

	std::vector<double> path_joint = joint2_shrink;
	path_joint[0] = path_joint[0] + (pick_joint.back()[0] - path_joint[0]) * insert_rate;
	path_joint[4] = path_joint[4] + (pick_joint.back()[4] - path_joint[4]) * insert_rate;
	path_joint[5] = pick_joint.back()[5];
	out_joint.push_back(path_joint);

	for (std::vector<double>& one : out_joint)
	{
		exe_joint.push_back(one);
	}
	for (std::vector<double>& one : pick_joint)
	{
		exe_joint.push_back(one);
	}
	for (int i = out_joint.size() - 1; i >= 0; i--)
	{
		exe_joint.push_back(out_joint[i]);
	}
	exe_joint.push_back(joint2_shrink);
	exe_joint.push_back(start_joint);

	std::cout << "采摘点处关节角(deg)：" << std::endl;
	for (int i = 0; i < 6; i++)
	{
		std::cout << pick_joint[4][i] * 180.0 / pi << " ";
	}
	std::cout << std::endl;

	return exe_joint;
}