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
	piper_d6(0.094 + 0.125),         // 第六连杆+末端执行器长度   0.150/0.175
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



//Myself_4,写于20260120，在Myself_3基础上添加机械臂Yaw角度范围
std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
{
	px = pos[0], py = pos[1], pz = pos[2];
	std::vector<std::vector<double>> pick_joint;
	double A;
	double roll_angle = end_tool_rotate_angle * rate;

	// ========================================================================
	// 角度限制参数
	// ========================================================================
	double max_robot_yaw = 170.0;  // 最大允许角度（度）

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

	// 左侧采摘：py > 0
	if (py > 0)
	{
		if (robot_direction == -1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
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
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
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
		else if (robot_direction == 1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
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
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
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
		else if (robot_direction == 0)
		{
			if (px > 0)
			{
				A = limit_angle(0.0);

				if (cal_test(px, py, pz, A) && cal_test(px - dis_c, py, pz, A))
				{
					std::vector<double> mid_joint = cal(px - dis_c, py, pz, A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px - dis_c * 0.75, py, pz, A);
					mid_joint2[5] = roll_angle;
					pick_joint.push_back(mid_joint2);

					std::vector<double> mid_joint3 = cal(px - dis_c * 0.5, py, pz, A);
					mid_joint3[5] = roll_angle;
					pick_joint.push_back(mid_joint3);

					std::vector<double> mid_joint4 = cal(px - dis_c * 0.25, py, pz, A);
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
				A = limit_angle(180.0);

				if (cal_test(px, py, pz, A) && cal_test(px + dis_c, py, pz, A))
				{
					std::vector<double> mid_joint = cal(px + dis_c, py, pz, A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px + dis_c * 0.75, py, pz, A);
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

		if (pick_joint.size() > 0)
		{
			if (pick_joint[4][0] * (45.0 / atan(1.0)) > 160.0)
			{
				std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
				return {};
			}
			if (pick_joint[4][0] * (45.0 / atan(1.0)) < -90.0)
			{
				std::cout << "采摘点逆解第一关节角过小：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
				return {};
			}
		}
	}
	else  // py < 0 (右侧采摘)
	{
		if (robot_direction == -1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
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
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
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
		else if (robot_direction == 1)
		{
			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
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
			else if (end_tool_rotate_angle_1 > 90 && end_tool_rotate_angle_1 <= 180)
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
		else if (robot_direction == 0)
		{
			if (px > 0)
			{
				A = limit_angle(0.0);

				if (cal_test(px, py, pz, -A) && cal_test(px - dis_c, py, pz, -A))
				{
					std::vector<double> mid_joint = cal(px - dis_c, py, pz, -A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px - dis_c * 0.75, py, pz, -A);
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

				if (cal_test(px, py, pz, -A) && cal_test(px + dis_c, py, pz, -A))
				{
					std::vector<double> mid_joint = cal(px + dis_c, py, pz, -A);
					mid_joint[5] = roll_angle;
					pick_joint.push_back(mid_joint);

					std::vector<double> mid_joint2 = cal(px + dis_c * 0.75, py, pz, -A);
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

		if (pick_joint.size() > 0)
		{
			if (pick_joint[4][0] * (45.0 / atan(1.0)) < -140.0)
			{
				std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
				return {};
			}
			if (pick_joint[4][0] * (45.0 / atan(1.0)) > 90.0)
			{
				std::cout << "采摘点逆解第一关节角过小：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
				return {};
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

	// ✅✅✅ 【关键修正】角度连续性处理 - 确保最短路径旋转
	std::vector<double> reference = joint2_shrink;
	for (auto& target_joint : pick_joint)
	{
		for (int j = 0; j < 6; j++)
		{
			double diff = target_joint[j] - reference[j];

			// 规范化到最短路径 [-π, π]
			while (diff > pi) {
				target_joint[j] -= pi_2;
				diff -= pi_2;
			}
			while (diff < -pi) {
				target_joint[j] += pi_2;
				diff += pi_2;
			}
		}
		reference = target_joint;  // 更新参考点（重要！）
	}

	// ✅ 调试输出
	std::cout << "=== 角度连续性检查 ===" << std::endl;
	std::cout << "收缩位置 J1: " << joint2_shrink[0] * 180.0 / pi << "°" << std::endl;
	std::cout << "采摘位置 J1: " << pick_joint[4][0] * 180.0 / pi << "°" << std::endl;
	std::cout << "角度差 J1: " << (pick_joint[4][0] - joint2_shrink[0]) * 180.0 / pi << "°" << std::endl;
	std::cout << "收缩位置 J5: " << joint2_shrink[4] * 180.0 / pi << "°" << std::endl;
	std::cout << "采摘位置 J5: " << pick_joint[4][4] * 180.0 / pi << "°" << std::endl;
	std::cout << "角度差 J5: " << (pick_joint[4][4] - joint2_shrink[4]) * 180.0 / pi << "°" << std::endl;
	std::cout << "收缩位置 J6: " << joint2_shrink[5] * 180.0 / pi << "°" << std::endl;
	std::cout << "采摘位置 J6: " << pick_joint[4][5] * 180.0 / pi << "°" << std::endl;
	std::cout << "角度差 J6: " << (pick_joint[4][5] - joint2_shrink[5]) * 180.0 / pi << "°" << std::endl;
	std::cout << "=======================" << std::endl;

	// 原有的过渡点逻辑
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

	return exe_joint;  // 轨迹点总数：15个（保持不变）
}



//Myself_3，写于20260117
//std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
//{
//	px = pos[0], py = pos[1], pz = pos[2];
//	std::vector<std::vector<double>> pick_joint;
//	double A;
//	double roll_angle = end_tool_rotate_angle * rate;
//
//	// 左侧采摘：py > 0
//	if (py > 0)
//	{
//		if (robot_direction == -1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				A = 90.0 + end_tool_rotate_angle_1;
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
//				A = end_tool_rotate_angle_1 - 90.0;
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
//				A = 90.0 + end_tool_rotate_angle_1;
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
//				A = end_tool_rotate_angle_1 - 90.0;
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
//				A = 0.0;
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
//				A = 180.0;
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
//			A = 90.0;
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
//				A = 90.0 - end_tool_rotate_angle_1;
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
//				A = 270.0 - end_tool_rotate_angle_1;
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
//				A = 90.0 - end_tool_rotate_angle_1;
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
//				A = 270.0 - end_tool_rotate_angle_1;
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
//				A = 0.0;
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
//				A = 180.0;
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
//			A = 90.0;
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
//	// ✅✅✅ 【关键修正】角度连续性处理 - 确保最短路径旋转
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
//	// ✅ 调试输出
//	std::cout << "=== 角度连续性检查 ===" << std::endl;
//	std::cout << "收缩位置 J1: " << joint2_shrink[0] * 180.0 / pi << "°" << std::endl;
//	std::cout << "采摘位置 J1: " << pick_joint[4][0] * 180.0 / pi << "°" << std::endl;
//	std::cout << "角度差 J1: " << (pick_joint[4][0] - joint2_shrink[0]) * 180.0 / pi << "°" << std::endl;
//	std::cout << "收缩位置 J5: " << joint2_shrink[4] * 180.0 / pi << "°" << std::endl;
//	std::cout << "采摘位置 J5: " << pick_joint[4][4] * 180.0 / pi << "°" << std::endl;
//	std::cout << "角度差 J5: " << (pick_joint[4][4] - joint2_shrink[4]) * 180.0 / pi << "°" << std::endl;
//	std::cout << "收缩位置 J6: " << joint2_shrink[5] * 180.0 / pi << "°" << std::endl;
//	std::cout << "采摘位置 J6: " << pick_joint[4][5] * 180.0 / pi << "°" << std::endl;
//	std::cout << "角度差 J6: " << (pick_joint[4][5] - joint2_shrink[5]) * 180.0 / pi << "°" << std::endl;
//	std::cout << "=======================" << std::endl;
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

//Myself_2,写于20260117
//std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
//{
//	px = pos[0], py = pos[1], pz = pos[2];
//	std::vector<std::vector<double>> pick_joint;  // 采摘角度集合
//	double A;  // 传入cal_test的Yaw角（角度制）
//	//double roll_angle = end_tool_rotate_angle;  // Roll角（第六关节）(角度制)
//	double roll_angle = end_tool_rotate_angle * rate;  // Roll角（第六关节）(弧度制)
//
//
//	// 左侧采摘：py > 0
//	if (py > 0)
//	{
//		// 情况1：robot_stem_direction = -1（向左生长）
//		if (robot_direction == -1)
//		{
//			// 判断end_tool_rotate_angle_1的范围
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向左生长，位于内侧
//				A = 90.0 + end_tool_rotate_angle_1;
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
//				// 向左生长，位于外侧
//				A = end_tool_rotate_angle_1 - 90.0;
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
//		// 情况2：robot_stem_direction = 1（向右生长）
//		else if (robot_direction == 1)
//		{
//			// 判断end_tool_rotate_angle_1的范围
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向右生长，位于外侧
//				A = 90.0 + end_tool_rotate_angle_1;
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
//				// 向右生长，位于内侧
//				A = end_tool_rotate_angle_1 - 90.0;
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
//		// 情况3：robot_stem_direction = 0（居中生长）
//		else if (robot_direction == 0)
//		{
//			if (px > 0)
//			{
//				// 从左边接近（x坐标更小的位置）
//				A = 0.0;
//
//				// 从左侧接近，接近方向为负x方向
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
//			else  // px < 0
//			{
//				// 从右边接近（x坐标更大的位置）
//				A = 180.0;
//
//				// 从右侧接近，接近方向为正x方向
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
//		// 情况4：robot_stem_direction = 2（垂直生长）
//		else if (robot_direction == 2)
//		{
//			A = 90.0;
//			roll_angle = 0.0;  // 垂直生长时Roll角为0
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
//		// 第一关节限位检查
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
//
//
//	else  // py < 0
//	{
//		// 情况1：robot_stem_direction = -1（向左生长）
//		if (robot_direction == -1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向左生长，位于内侧
//				A = 90.0 - end_tool_rotate_angle_1;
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
//				// 向左生长，位于外侧
//				A = 270.0 - end_tool_rotate_angle_1;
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
//		// 情况2：robot_stem_direction = 1（向右生长）
//		else if (robot_direction == 1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向右生长，位于外侧
//				A = 90.0 - end_tool_rotate_angle_1;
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
//				// 向右生长，位于内侧
//				A = 270.0 - end_tool_rotate_angle_1;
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
//		// 情况3：robot_stem_direction = 0（居中生长）
//		else if (robot_direction == 0)
//		{
//			if (px > 0)
//			{
//				// 从右边接近（x坐标更小的位置）
//				A = 0.0;
//
//				// 从右侧接近，接近方向为负x方向，y不变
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
//			else  // px < 0
//			{
//				// 从左边接近（x坐标更大的位置）
//				A = 180.0;
//
//				// 从左侧接近，接近方向为正x方向，y不变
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
//		// 情况4：robot_stem_direction = 2（垂直生长）
//		else if (robot_direction == 2)
//		{
//			A = 90.0;
//			roll_angle = 0.0;  // 垂直生长时Roll角为0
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
//		// 第一关节限位检查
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
//
//	// ========================================================================
//	// 构建完整轨迹
//	// ========================================================================
//	if (pick_joint.size() == 0)
//	{
//		return {};
//	}
//
//	std::cout << "采摘点处关节角：" << std::endl;
//	for (int i = 0; i < 6; i++)
//	{
//		std::cout << pick_joint[4][i] * (45.0 / atan(1.0)) << " ";
//	}
//	std::cout << std::endl;
//
//	std::vector<std::vector<double>> exe_joint;	//实际完整路径
//	std::vector<std::vector<double>> out_joint;	//插值的角度集合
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
//	// ✅✅✅ 【关键修正】角度连续性处理 - 确保最短路径旋转
//	// 处理所有6个关节，但重点是第5关节（索引4）和第6关节（索引5）
//	for (int joint_idx = 0; joint_idx < 6; joint_idx++)
//	{
//		double start_angle = joint2_shrink[joint_idx];
//		double target_angle = pick_joint.back()[joint_idx];
//
//		// 计算角度差
//		double diff = target_angle - start_angle;
//
//		// 将角度差规范化到 [-π, π] 范围内，确保最短路径
//		while (diff > pi) {
//			target_angle -= pi_2;
//			diff -= pi_2;
//		}
//		while (diff < -pi) {
//			target_angle += pi_2;
//			diff += pi_2;
//		}
//
//		// 将修正后的角度应用到所有采摘点
//		for (auto& joint_vec : pick_joint) {
//			joint_vec[joint_idx] = target_angle;
//		}
//	}
//
//	// ✅ 调试输出：打印关键角度信息
//	std::cout << "=== 角度连续性检查 ===" << std::endl;
//	std::cout << "收缩位置 J5: " << joint2_shrink[4] * (45.0 / atan(1.0)) << "°" << std::endl;
//	std::cout << "采摘位置 J5 (修正前): " << pick_joint[4][4] * (45.0 / atan(1.0)) << "°" << std::endl;
//	std::cout << "采摘位置 J5 (修正后): " << pick_joint.back()[4] * (45.0 / atan(1.0)) << "°" << std::endl;
//	std::cout << "角度差: " << (pick_joint.back()[4] - joint2_shrink[4]) * (45.0 / atan(1.0)) << "°" << std::endl;
//	std::cout << "收缩位置 J6: " << joint2_shrink[5] * (45.0 / atan(1.0)) << "°" << std::endl;
//	std::cout << "采摘位置 J6 (修正后): " << pick_joint.back()[5] * (45.0 / atan(1.0)) << "°" << std::endl;
//	std::cout << "=======================" << std::endl;
//	// ✅✅✅ 【角度连续性处理结束】
//
//	// 添加平滑过渡点
//	std::vector<double> transition_joint_1 = joint2_shrink;
//	transition_joint_1[0] = joint2_shrink[0] + (pick_joint.back()[0] - joint2_shrink[0]) * 0.25;
//	transition_joint_1[4] = joint2_shrink[4] + (pick_joint.back()[4] - joint2_shrink[4]) * 0.25;
//	transition_joint_1[5] = joint2_shrink[5] + (pick_joint.back()[5] - joint2_shrink[5]) * 0.25;
//	exe_joint.push_back(transition_joint_1);
//
//	std::vector<double> transition_joint_2 = joint2_shrink;
//	transition_joint_2[0] = joint2_shrink[0] + (pick_joint.back()[0] - joint2_shrink[0]) * 0.50;
//	transition_joint_2[4] = joint2_shrink[4] + (pick_joint.back()[4] - joint2_shrink[4]) * 0.50;
//	transition_joint_2[5] = joint2_shrink[5] + (pick_joint.back()[5] - joint2_shrink[5]) * 0.50;
//	exe_joint.push_back(transition_joint_2);
//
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
//
//	exe_joint.push_back(transition_joint_2);
//	exe_joint.push_back(transition_joint_1);
//
//	exe_joint.push_back(joint2_shrink);
//	exe_joint.push_back(start_joint);
//
//	return exe_joint;
//}

//MYself_1,可用大多数情况，但是偶尔会出现实际Yaw角度在初始位置时朝负方向旋转从而导致机械臂于末端碰撞，全部注释掉于20260117
//std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
//{
//	px = pos[0], py = pos[1], pz = pos[2];
//	std::vector<std::vector<double>> pick_joint;  // 采摘角度集合
//	double A;  // 传入cal_test的Yaw角（角度制）
//	//double roll_angle = end_tool_rotate_angle;  // Roll角（第六关节）(角度制)
//	double roll_angle = end_tool_rotate_angle * rate;  // Roll角（第六关节）(弧度制)
//
//
//	// 左侧采摘：py > 0
//	if (py > 0)
//	{
//		// 情况1：robot_stem_direction = -1（向左生长）
//		if (robot_direction == -1)
//		{
//			// 判断end_tool_rotate_angle_1的范围
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向左生长，位于内侧
//				A = 90.0 + end_tool_rotate_angle_1;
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
//				// 向左生长，位于外侧
//				A = end_tool_rotate_angle_1 - 90.0;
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
//		// 情况2：robot_stem_direction = 1（向右生长）
//		else if (robot_direction == 1)
//		{
//			// 判断end_tool_rotate_angle_1的范围
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向右生长，位于外侧
//				A = 90.0 + end_tool_rotate_angle_1;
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
//				// 向右生长，位于内侧
//				A = end_tool_rotate_angle_1 - 90.0;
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
//		// 情况3：robot_stem_direction = 0（居中生长）
//		else if (robot_direction == 0)
//		{
//			if (px > 0)
//			{
//				// 从左边接近（x坐标更小的位置）
//				A = 0.0;
//
//				// 从左侧接近，接近方向为负x方向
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
//			else  // px < 0
//			{
//				// 从右边接近（x坐标更大的位置）
//				A = 180.0;
//
//				// 从右侧接近，接近方向为正x方向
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
//		// 情况4：robot_stem_direction = 2（垂直生长）
//		else if (robot_direction == 2)
//		{
//			A = 90.0;
//			roll_angle = 0.0;  // 垂直生长时Roll角为0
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
//		// 第一关节限位检查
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
//
//
//	else  // py < 0
//	{
//		// 情况1：robot_stem_direction = -1（向左生长）
//		if (robot_direction == -1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向左生长，位于内侧
//				A = 90.0 - end_tool_rotate_angle_1;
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
//				// 向左生长，位于外侧
//				A = 270.0- end_tool_rotate_angle_1;
//
//				if (cal_test(px, py, pz, -A) && cal_test(px + dis_x , py + dis_y , pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_x , py + dis_y , pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_x * 0.75 , py + dis_y * 0.75 , pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_x * 0.5 , py + dis_y * 0.5 , pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_x * 0.25 , py + dis_y * 0.25 , pz, -A);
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
//		// 情况2：robot_stem_direction = 1（向右生长）
//		else if (robot_direction == 1)
//		{
//			if (end_tool_rotate_angle_1 >= 0 && end_tool_rotate_angle_1 <= 90)
//			{
//				// 向右生长，位于外侧
//				A = 90.0 - end_tool_rotate_angle_1;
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
//				// 向右生长，位于内侧
//				A = 270.0 - end_tool_rotate_angle_1;
//
//				if (cal_test(px, py, pz, -A) && cal_test(px + dis_x , py + dis_y , pz, -A))
//				{
//					std::vector<double> mid_joint = cal(px + dis_x , py + dis_y , pz, -A);
//					mid_joint[5] = roll_angle;
//					pick_joint.push_back(mid_joint);
//
//					std::vector<double> mid_joint2 = cal(px + dis_x * 0.75 , py + dis_y * 0.75 , pz, -A);
//					mid_joint2[5] = roll_angle;
//					pick_joint.push_back(mid_joint2);
//
//					std::vector<double> mid_joint3 = cal(px + dis_x * 0.5 , py + dis_y * 0.5 , pz, -A);
//					mid_joint3[5] = roll_angle;
//					pick_joint.push_back(mid_joint3);
//
//					std::vector<double> mid_joint4 = cal(px + dis_x * 0.25 , py + dis_y * 0.25 , pz, -A);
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
//		// 情况3：robot_stem_direction = 0（居中生长）
//		else if (robot_direction == 0)
//		{
//			if (px > 0)
//			{
//				// 从右边接近（x坐标更小的位置）
//				A = 0.0;
//
//				// 从右侧接近，接近方向为负x方向，y不变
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
//			else  // px < 0
//			{
//				// 从左边接近（x坐标更大的位置）
//				A = 180.0;
//
//				// 从左侧接近，接近方向为正x方向，y不变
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
//		// 情况4：robot_stem_direction = 2（垂直生长）
//		else if (robot_direction == 2)
//		{
//			A = 90.0;
//			roll_angle = 0.0;  // 垂直生长时Roll角为0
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
//		// 第一关节限位检查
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
//
//	// ========================================================================
//	// 构建完整轨迹
//	// ========================================================================
//	if (pick_joint.size() == 0)
//	{
//		return {};
//	}
//
//	std::cout << "采摘点处关节角：" << std::endl;
//	for (int i = 0; i < 6; i++)
//	{
//		std::cout << pick_joint[4][i] * (45.0 / atan(1.0)) << " ";
//	}
//	std::cout << std::endl;
//
//	std::vector<std::vector<double>> exe_joint;	//实际完整路径
//	std::vector<std::vector<double>> out_joint;	//插值的角度集合
//
//	double start_pos[4] = { 0.550, 0.0, 0.295, 0.0 };	//初始位置，机械臂示教器初始位置 x=0.38(末端长度为0.17)   [示教器xyz：0.38，0.00，0.378  关节角：0.438769 0.0962921 2.32231 2.22602 1.13203 0]
//	double joint2_shrink_pos[4] = { 0.360, 0.0, 0.42, 20.0 };	//使机械臂收缩，避免碰撞到周围障碍物，机械臂示教器初始位置x = 0.30, 即末端长度为0.17；
//
//	std::vector<double> start_joint = cal(start_pos[0], start_pos[1], start_pos[2], start_pos[3]);
//	std::vector<double> joint2_shrink = cal(joint2_shrink_pos[0], joint2_shrink_pos[1], joint2_shrink_pos[2], joint2_shrink_pos[3]);
//
//	start_joint_ = start_joint;
//	exe_joint.push_back(start_joint);	//初始位置
//	exe_joint.push_back(joint2_shrink); //收缩位置
//
//	std::vector<double> path_joint = joint2_shrink;
//	path_joint[0] = path_joint[0] + (pick_joint.back()[0] - path_joint[0]) * insert_rate;
//	path_joint[4] = path_joint[4] + (pick_joint.back()[4] - path_joint[4]) * insert_rate;
//	path_joint[5] = pick_joint.back()[5];
//	out_joint.push_back(path_joint);	//过渡位置
//
//	for (std::vector<double>& one : out_joint)	//过渡位置添加至路径
//	{
//		exe_joint.push_back(one);
//	}
//	for (std::vector<double>& one : pick_joint)	//4逼近点+1采摘点+4逼近点
//	{
//		exe_joint.push_back(one);
//	}
//	for (int i = out_joint.size() - 1; i >= 0; i--)	//过渡位置
//	{
//		exe_joint.push_back(out_joint[i]);
//	}
//	exe_joint.push_back(joint2_shrink);	//收缩位置
//	exe_joint.push_back(start_joint);	//初始位置
//
//	return exe_joint;		// 轨迹点总数  正常情况：含15关节角度集合  (初始位置 --> 收缩位置 --> 过渡位置 -->  4逼近位置 --> 采摘位置 --> 4逼近位置 --> 过渡位置 --> 收缩位置 -->初始位置)
//}



//PYS逻辑代码
//std::vector<std::vector<double>> Motion_Plan::m_plan(double* pos, int flag_, double end_tool_rotate_angle)
//{
//	px = pos[0], py = pos[1], pz = pos[2];
//	flag = flag_;
//	std::vector<std::vector<double>> pick_joint;		//采摘角度集合
//	double end_angle;
//
//	if (py > 0)					
//	{
//		if (flag == 0 && py <= cut_dis)  //   垂直生长    90°	位于内侧
//		{
//			if (cal_test(px, py, pz, angle_3) && cal_test(px, py - dis_c, pz, angle_3)) 
//			{
//				std::vector<double> mid_joint = cal(px, py - dis_c, pz, angle_3);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px, py - dis_c * 0.75, pz, angle_3);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px, py - dis_c * 0.5, pz, angle_3);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px, py - dis_c * 0.25, pz, angle_3);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//
//				std::vector<double> target_joint = cal(px, py, pz, angle_3);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = angle_3; 
//			}
//		}
//		else if (flag == 2 && py <= cut_dis)  //   向左生长    110°	位于内侧
//		{
//			if (cal_test(px, py, pz, angle_1) && cal_test(px + dis_x, py - dis_y, pz, angle_1))
//			{
//				std::vector<double> mid_joint = cal(px + dis_x, py - dis_y, pz, angle_1);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py - dis_y * 0.75, pz, angle_1);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py - dis_y * 0.5, pz, angle_1);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py - dis_y * 0.25, pz, angle_1);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//				std::vector<double> target_joint = cal(px, py, pz, angle_1);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = angle_1; 
//			}
//		}
//		else if (flag == 1 && py <= cut_dis)  //   向右生长    70°	位于内侧
//		{
//
//			if (cal_test(px, py, pz, angle_2) && cal_test(px - dis_x, py - dis_y, pz, angle_2))
//			{
//				std::vector<double> mid_joint = cal(px - dis_x, py - dis_y, pz, angle_2);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px - dis_x * 0.75, py - dis_y * 0.75, pz, angle_2);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px - dis_x * 0.5, py - dis_y * 0.5, pz, angle_2);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px - dis_x * 0.25, py - dis_y * 0.25, pz, angle_2);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//				std::vector<double> target_joint = cal(px, py, pz, angle_2);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = angle_2; 
//			}
//		}
//		else if (flag == 2 && py > cut_dis)  //   向左生长    70°	位于外侧
//		{
//			if (cal_test(px, py, pz, angle_2) && cal_test(px - dis_x * big_rate, py - dis_y * big_rate, pz, angle_2))
//			{
//				std::vector<double> mid_joint = cal(px - dis_x * big_rate, py - dis_y * big_rate, pz, angle_2);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px - dis_x * 0.75 * big_rate, py - dis_y * 0.75 * big_rate, pz, angle_2);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px - dis_x * 0.5 * big_rate, py - dis_y * 0.5 * big_rate, pz, angle_2);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px - dis_x * 0.25 * big_rate, py - dis_y * 0.25 * big_rate, pz, angle_2);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//				std::vector<double> target_joint = cal(px, py, pz, angle_2);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = angle_2;
//			}
//		}
//		else  //   向右生长    110°	位于外侧
//		{
//			if (cal_test(px, py, pz, angle_1) && cal_test(px + dis_x, py - dis_y, pz, angle_1)) 
//			{
//				std::vector<double> mid_joint = cal(px + dis_x, py - dis_y, pz, angle_1);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py - dis_y * 0.75, pz, angle_1);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py - dis_y * 0.5, pz, angle_1);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py - dis_y * 0.25, pz, angle_1);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//
//				std::vector<double> target_joint = cal(px, py, pz, angle_1);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = angle_1;
//			}
//		}
//		if (pick_joint[0][0] * (45.0 / atan(1.0)) > 160.0)    //第一关节限位
//		{
//			std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//			return {};
//		}
//		if (pick_joint[0][0] * (45.0 / atan(1.0)) < -90.0)
//		{
//			std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//			return {};
//		}
//	}
//
//	else 
//	{
//		if (flag == 0 && py >= -cut_dis)  //   垂直生长    -90°	位于内侧
//		{
//			if (cal_test(px, py, pz, -angle_3) && cal_test(px, py + dis_c, pz, -angle_3))
//			{
//				std::vector<double> mid_joint = cal(px, py + dis_c, pz, -angle_3);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px, py + dis_c * 0.75, pz, -angle_3);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px, py + dis_c * 0.5, pz, -angle_3);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px, py + dis_c * 0.25, pz, -angle_3);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//				std::vector<double> target_joint = cal(px, py, pz, -angle_3);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = -angle_3;
//			}
//		}
//		else if (flag == 2 && py >= -cut_dis)  //   向左生长    -70°	位于内侧
//		{
//			if (cal_test(px, py, pz, -angle_2) && cal_test(px - dis_x, py + dis_y, pz, -angle_2)) 
//			{
//				std::vector<double> mid_joint = cal(px - dis_x, py + dis_y, pz, -angle_2);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px - dis_x * 0.75, py + dis_y * 0.75, pz, -angle_2);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px - dis_x * 0.5, py + dis_y * 0.5, pz, -angle_2);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px - dis_x * 0.25, py + dis_y * 0.25, pz, -angle_2);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//
//				std::vector<double> target_joint = cal(px, py, pz, -angle_2);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = -angle_2;
//			}
//		}
//		else if (flag == 1 && py >= -cut_dis)  //   向右生长    -110°	位于内侧
//		{
//			if (cal_test(px, py, pz, -angle_1) && cal_test(px + dis_x, py + dis_y, pz, -angle_1))
//			{
//				std::vector<double> mid_joint = cal(px + dis_x, py + dis_y, pz, -angle_1);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px + dis_x, py + dis_y * 0.75, pz, -angle_1);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px + dis_x, py + dis_y * 0.5, pz, -angle_1);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px + dis_x, py + dis_y * 0.25, pz, -angle_1);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//
//				std::vector<double> target_joint = cal(px, py, pz, -angle_1);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = -angle_1;
//			}
//		}
//		else if (flag == 2 && py < -cut_dis)  //   向左生长    -110°	位于远侧
//		{
//			if (cal_test(px, py, pz, -angle_1) && cal_test(px + dis_x, py + dis_y, pz, -angle_1)) 
//			{
//				std::vector<double> mid_joint = cal(px + dis_x, py + dis_y, pz, -angle_1);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px + dis_x * 0.75, py + dis_y * 0.75, pz, -angle_1);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px + dis_x * 0.5, py + dis_y * 0.5, pz, -angle_1);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px + dis_x * 0.25, py + dis_y * 0.25, pz, -angle_1);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//
//				std::vector<double> target_joint = cal(px, py, pz, -angle_1);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = -angle_1;
//			}
//		}
//		else  //   向右生长    -70°	位于远侧
//		{
//			if (cal_test(px, py, pz, -angle_2) && cal_test(px - dis_x * big_rate, py + dis_y * big_rate, pz, -angle_2))
//			{
//				std::vector<double> mid_joint = cal(px - dis_x * big_rate, py + dis_y * big_rate, pz, -angle_2);
//				mid_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint);
//
//				std::vector<double> mid_joint2 = cal(px - dis_x * 0.75 * big_rate, py + dis_y * 0.75 * big_rate, pz, -angle_2);
//				mid_joint2[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint2);
//
//				std::vector<double> mid_joint3 = cal(px - dis_x * 0.5 * big_rate, py + dis_y * 0.5 * big_rate, pz, -angle_2);
//				mid_joint3[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint3);
//
//				std::vector<double> mid_joint4 = cal(px - dis_x * 0.25 * big_rate, py + dis_y * 0.25 * big_rate, pz, -angle_2);
//				mid_joint4[5] = end_tool_rotate_angle;
//				pick_joint.push_back(mid_joint4);
//
//
//				std::vector<double> target_joint = cal(px, py, pz, -angle_2);
//				target_joint[5] = end_tool_rotate_angle;
//				pick_joint.push_back(target_joint);
//
//				pick_joint.push_back(mid_joint4);
//				pick_joint.push_back(mid_joint3);
//				pick_joint.push_back(mid_joint2);
//				pick_joint.push_back(mid_joint);
//				end_angle = -angle_2;
//			}
//		}
//		if (pick_joint[0][0] * (45.0 / atan(1.0)) < -140.0)    //第一关节限位
//		{
//			std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//			return {};
//		}
//		if (pick_joint[0][0] * (45.0 / atan(1.0)) > 90.0)
//		{
//			std::cout << "采摘点逆解第一关节角过大：" << pick_joint[4][0] * (45.0 / atan(1.0)) << " ,为避免碰撞相机，不进行采摘！" << std::endl;
//			return {};
//		}
//	}
//
//	std::cout << "采摘点处关节角：" << std::endl;
//	for (int i = 0; i < 6; i++)
//	{
//		std::cout << pick_joint[4][i] * (45.0 / atan(1.0)) << " "; 
//	}
//	std::cout << std::endl;
//
//
//	std::vector<std::vector<double>> exe_joint;//实际完整路径
//	std::vector<std::vector<double>> out_joint;//插值的角度集合
//	double start_pos[4] = { 0.550, 0.0, 0.295, 0.0 };//初始位置，机械臂示教器初始位置 x=0.38(末端长度为0.17)   [示教器xyz：0.38，0.00，0.378  关节角：0.438769 0.0962921 2.32231 2.22602 1.13203 0]
//	double joint2_shrink_pos[4] = { 0.360, 0.0, 0.42, 20.0 }; //使机械臂收缩，避免碰撞到周围障碍物，机械臂示教器初始位置x = 0.30, 即末端长度为0.17；
//	std::vector<double> start_joint = cal(start_pos[0], start_pos[1], start_pos[2], start_pos[3]);
//	std::vector<double> joint2_shrink = cal(joint2_shrink_pos[0], joint2_shrink_pos[1], joint2_shrink_pos[2], joint2_shrink_pos[3]);
//
//	start_joint_ = start_joint;
//	exe_joint.push_back(start_joint);				//初始位置
//	exe_joint.push_back(joint2_shrink);				//收缩位置
//
//	if (pick_joint.size() == 0) 
//	{
//		return {};
//	}
//	else 
//	{
//		std::vector<double> path_joint = joint2_shrink;
//
//		path_joint[0] = path_joint[0] + (pick_joint.back()[0] - path_joint[0]) * insert_rate;
//		path_joint[4] = path_joint[4] + (pick_joint.back()[4] - path_joint[4]) * insert_rate;
//		path_joint[5] = pick_joint.back()[5];
//		out_joint.push_back(path_joint);			//过渡位置
//	}
//
//	for (std::vector<double>& one : out_joint)
//	{//过渡位置
//		exe_joint.push_back(one);
//	}
//	for (std::vector<double>& one : pick_joint)
//	{//4逼近点+1采摘点+4逼近点
//		exe_joint.push_back(one);
//	}
//	for (int i = out_joint.size() - 1; i >= 0; i--)
//	{//过渡位置
//		exe_joint.push_back(out_joint[i]);
//	}
//	exe_joint.push_back(joint2_shrink);				//收缩位置
//	exe_joint.push_back(start_joint);				//初始位置
//
//	return exe_joint;		// 轨迹点总数  正常情况：含15关节角度集合  (初始位置 --> 收缩位置 --> 过渡位置 -->  4逼近位置 --> 采摘位置 --> 4逼近位置 --> 过渡位置 --> 收缩位置 -->初始位置)
//}