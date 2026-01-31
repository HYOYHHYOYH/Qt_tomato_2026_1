#include "auboi5.h"

//定义全局变量
string g_robot_addr = "192.168.1.5";         // 真实机械臂IP地址
//string g_robot_addr = "192.168.131.128";   //虚拟机 机械臂IP地址

//double g_arm_joint_move_max_vel = 50.0;      //机械臂关节运动最大速度
//double g_arm_joint_move_max_acc = 50.0;	     //机械臂关节运动最大加速度
//double g_arm_end_move_max_vel = 100.0;       //机械臂末端运动最大速度
//double g_arm_end_max_acc = 100.0;            //机械臂末端运动最加大速度
double g_arm_joint_move_max_vel = 30.0;      //机械臂关节运动最大速度
double g_arm_joint_move_max_acc = 30.0;	     //机械臂关节运动最大加速度
double g_arm_end_move_max_vel = 70.0;       //机械臂末端运动最大速度
double g_arm_end_max_acc = 70.0;            //机械臂末端运动最加大速度
double g_origin_pose[6] = {					 //机械臂初始化姿态、弧度制
		10.327 / 180 * M_PI,
		15.375 / 180 * M_PI,
		134.050 / 180 * M_PI,
		117.050 / 180 * M_PI,
		86.637 / 180 * M_PI,
		0.0 / 180 * M_PI };
RSHD g_rshd = RS_FAILED;					 //机械臂控制上下文句柄

aubo_robot_namespace::ToolInEndDesc user_Tool = {
	{0,0,0.132},							 //工具相对法兰盘的位置
	{1,0,0,0}								 //工具相对法兰盘的姿态
};                                           //末端执行器运动学参数


//连接机械臂
bool AuboRobotLogin(RSHD& rshd, const char* addr, int port)      //使用引用传递是因为 rs_create_context(&rshd) 可能修改了 rshd 的值
{
	bool result = false;
	rshd = RS_FAILED;

	//初始化机械臂控制库
	if (rs_initialize() == RS_SUCC)
	{
		//创建机械臂控制上下文句柄
		if (rs_create_context(&rshd) == RS_SUCC)
		{
			//链接机械臂服务器
			if (rs_login(rshd, addr, port) == RS_SUCC)
			{
				cout << "机械臂连接成成功……\n" << endl;
				result = true;
			}
			else
			{
				cout << "链接机械臂服务器失败……\n" << endl;
			}
		}
		else
		{
			cout << "创建机械臂控制上下文句柄失败……\n" << endl;
		}
	}
	else
	{
		cout << "初始化机械臂控制库失败……\n" << endl;
	}
	return result;
}


//启动机械臂
bool AuboRobotStartup(RSHD rshd)
{
	bool result = false;

	//末端执行器动力学参数设置
	ToolDynamicsParam user_tool_dynamics;
	user_tool_dynamics.payload = 0.25;      // 末端执行器重量 单位 kg
	user_tool_dynamics.positionX = 0;       // x轴方向上的重心偏移 单位 m
	user_tool_dynamics.positionY = -0.025;  // y轴方向上的重心偏移 单位 m
	user_tool_dynamics.positionZ = 0.05;    // z轴方向上的重心偏移 单位 m 
	if (rs_set_tool_dynamics_param(rshd, &user_tool_dynamics) == RS_SUCC)
	{
		cout << "设置末端执行器的动力学参数成功" << endl;
	}
	else
	{
		cout << "设置末端执行器的动力学参数失败" << endl;
	}

	//末端执行器运动学参数设置
	if (rs_set_tool_end_param(rshd, &user_Tool) == RS_SUCC)
	{
		cout << "设置末端执行器的运动学参数成功" << endl;
	}
	else
	{
		cout << "设置末端执行器的运动学参数失败" << endl;
	}

	//机械臂碰撞等级
	uint8 colli_class = 10;

	//机械臂启动是否读取姿态（默认开启）
	bool read_pos = true;

	//机械臂侦测碰撞检测（默认开启）
	bool static_colli_detect = true;

	//机械臂最大加速度（系统自动控制，默认为30000)
	int board_maxacc = 30000;

	//定义一个变量用于接收启动后的状态
	ROBOT_SERVICE_STATE state;

	//启动机械臂
	if (rs_robot_startup(rshd, &user_tool_dynamics, colli_class, read_pos, static_colli_detect, board_maxacc, &state) == RS_SUCC)
	{
		result = true;
		cout << "机械臂启动成功，当前状态为:" << state << endl;
	}
	else
	{
		cout << "机械臂启动失败" << endl;
	}
	return result;
}


//机械臂轴动至初始位置
bool AuboRobotJointToStart(RSHD rshd)
{
	bool result = false;
	if (rs_move_joint(rshd, g_origin_pose) == RS_SUCC)
	{
		result = true;
		cout << "机械臂轴动至初始位姿成功" << endl;
	}
	else
	{
		cout << "机械臂轴动至初始位姿失败" << endl;
	}
	return result;
}


//初始化机械臂
bool AuboRobotInitialize(RSHD& rshd, bool& status)
{
	rs_get_login_status(rshd, &status);
	if (status)
	{
		//启动机械臂（必须是真实机械臂）
		if (!AuboRobotStartup(rshd))
		{
			return false;
		}

		// 初始化的运动属性
		if (rs_init_global_move_profile(rshd) == RS_SUCC)
		{
			cout << "机械臂初始化运动属性成功" << endl;
		}
		else
		{
			cout << "机械臂初始化运动属性失败" << endl;
			return false;
		}

		//设置关节空间型运动的最大加速度   单位：弧度/秒²
		aubo_robot_namespace::JointVelcAccParam jointMaxAcc;
		jointMaxAcc.jointPara[0] = g_arm_joint_move_max_acc / 180.0 * M_PI;
		jointMaxAcc.jointPara[1] = g_arm_joint_move_max_acc / 180.0 * M_PI;
		jointMaxAcc.jointPara[2] = g_arm_joint_move_max_acc / 180.0 * M_PI;
		jointMaxAcc.jointPara[3] = g_arm_joint_move_max_acc / 180.0 * M_PI;
		jointMaxAcc.jointPara[4] = g_arm_joint_move_max_acc / 180.0 * M_PI;
		jointMaxAcc.jointPara[5] = g_arm_joint_move_max_acc / 180.0 * M_PI;
		rs_set_global_joint_maxacc(rshd, &jointMaxAcc);

		//设置关节空间型运动的最大速度   单位：​弧度/秒
		aubo_robot_namespace::JointVelcAccParam jointMaxVelc;
		jointMaxVelc.jointPara[0] = g_arm_joint_move_max_vel / 180.0 * M_PI;
		jointMaxVelc.jointPara[1] = g_arm_joint_move_max_vel / 180.0 * M_PI;
		jointMaxVelc.jointPara[2] = g_arm_joint_move_max_vel / 180.0 * M_PI;
		jointMaxVelc.jointPara[3] = g_arm_joint_move_max_vel / 180.0 * M_PI;
		jointMaxVelc.jointPara[4] = g_arm_joint_move_max_vel / 180.0 * M_PI;
		jointMaxVelc.jointPara[5] = g_arm_joint_move_max_vel / 180.0 * M_PI;
		rs_set_global_joint_maxvelc(rshd, &jointMaxVelc);

		//设置机械臂末端最大加速度   单位：米/秒²   (笛卡尔空间型运动，直线运动也属于笛卡尔空间型)
		double end_move_max_acc = g_arm_end_max_acc / 1000.0;
		rs_set_global_end_max_line_acc(rshd, end_move_max_acc);      // 线加速度
		rs_set_global_end_max_angle_acc(rshd, end_move_max_acc);     // 角加速度

		//设置机械臂末端最大速度   单位：米/秒
		double end_move_max_vel = g_arm_end_move_max_vel / 1000.0;
		rs_set_global_end_max_line_velc(rshd, end_move_max_vel);     // 线速度
		rs_set_global_end_max_angle_velc(rshd, end_move_max_vel);    // 角速度

		//机械臂轴动到初始位姿(关节空间型运动)
		if (AuboRobotJointToStart(rshd))
		{
			return true;
		}
		else
		{
			return false;
		}
	}
	else
	{
		cout << "机械臂未连接" << endl;
		return false;
	}
}


//夹剪果梗
void CutTargetStem(RSHD rshd, int signal)
{
	/************************************************************************/
	/*
	"T_DI/O_01" 和 "T_DI/O_03" 是示教器上预设的IO端口名称
	 - IO_STATUS_INVALID：低电平
	 - IO_STATUS_VALID：高电平
	*/
	/************************************************************************/

	// 定义 I/O 口     IO_OUT 表示将该I/O口配置为输出口，用于向外部设备（如剪刀的驱动电路）发送控制信号
	rs_set_tool_io_type(rshd, TOOL_DIGITAL_IO_1, IO_OUT);
	rs_set_tool_io_type(rshd, TOOL_DIGITAL_IO_3, IO_OUT);

	//RobotToolDO, "T_DI/O_01";
	//RobotToolDO, "T_DI/O_03";

	//设置末端执行器电源
	rs_set_tool_power_type(rshd, OUT_24V);

	if (signal == 1)  //正转
	{
		cout << "末端执行器闭合" << endl;
		rs_set_tool_do_status(rshd, "T_DI/O_01", IO_STATUS_INVALID);
		Sleep(2000);
		rs_set_tool_do_status(rshd, "T_DI/O_01", IO_STATUS_VALID);
	}
	else if (signal == 2)  //反转
	{
		cout << "末端执行器张开" << endl;
		rs_set_tool_do_status(rshd, "T_DI/O_03", IO_STATUS_INVALID);
		Sleep(1000);
		rs_set_tool_do_status(rshd, "T_DI/O_03", IO_STATUS_VALID);
	}
	else if (signal == 3)  //复位  先闭合再张开
	{
		cout << "末端执行器复位" << endl;
		rs_set_tool_do_status(rshd, "T_DI/O_01", IO_STATUS_INVALID);
		Sleep(2000);
		rs_set_tool_do_status(rshd, "T_DI/O_01", IO_STATUS_VALID);
		Sleep(1000);
		rs_set_tool_do_status(rshd, "T_DI/O_03", IO_STATUS_INVALID);
		Sleep(1000);
		rs_set_tool_do_status(rshd, "T_DI/O_03", IO_STATUS_VALID);  //低电平
	}
	else
	{
		cout << "请输入正确的动作" << endl;
	}
}


//机械臂轴动至初始位置 -->初始位置小范围轴动 -->轴动至初始位置
void AuboRobotTurnMoveTarget(RSHD rshd)
{
	rs_move_joint(rshd, g_origin_pose);
	double turns[6];
	for (int i = 0; i < 6; i++)
	{
		if (i == 0)
		{
			turns[i] = g_origin_pose[i] + 0.17;
		}
		else
		{
			turns[i] = g_origin_pose[i];
		}
	}
	rs_move_joint(rshd, turns);
	rs_move_joint(rshd, g_origin_pose);
}


//采摘果梗
//bool PickTargetStem(RSHD rshd, const Pos pos, const int flag, double end_tool_rotate_angle)
//{
//	double target_pos[3] = { pos.x , pos.y , pos.z };	//机械臂基坐标系采摘点坐标
//	double ahead_dis = 0.020;							//提前到达距离
//	int result;
//	Motion_Plan mp;
//	bool success = true;
//	std::vector<std::vector<double>> exe_joint = mp.m_plan(target_pos, flag, end_tool_rotate_angle);
//	if (exe_joint.size() == 0)
//	{
//		std::cerr << "no solution!" << std::endl;
//		success = false;
//		return success;
//	}
//	else
//	{
//		double move_joint[6];
//		int total_waypoints = exe_joint.size();					//轨迹点总数
//		int halfway_index = total_waypoints / 2;				//向下取整
//		int current_i = 0;
//
//		result = rs_set_arrival_ahead_distance(g_rshd, ahead_dis);		//设置机械臂的"提前到位距离" - 让机械臂在距离目标点还有 ahead_dis时就认为已到达，可以开始执行下一个运动指令，提高运动效率，让轨迹更平滑，而不是一走一停
//
//		//去程
//		for (; current_i <= halfway_index; current_i++)
//		{
//			for (int i = 0; i < 6; i++)
//			{
//				move_joint[i] = exe_joint[current_i][i];
//			}
//			if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {}
//			else
//			{
//				for (int i = 0; i < 6; i++)
//				{
//					move_joint[i] = mp.start_joint_[i];
//				}
//				rs_move_joint(g_rshd, move_joint, true);
//				current_i = total_waypoints;
//				success = false;
//				break;
//			}
//		}
//
//		//采摘
//		result = rs_set_no_arrival_ahead(g_rshd);
//		current_i--;
//		if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {}
//		else
//		{
//			for (int i = 0; i < 6; i++)
//			{
//				move_joint[i] = mp.start_joint_[i];
//			}
//			rs_move_joint(g_rshd, move_joint, true);
//			current_i = total_waypoints;
//			success = false;
//		}
//		current_i++;
//		CutTargetStem(g_rshd, 1);	//夹爪闭合
//
//		//回程
//		result = rs_set_arrival_ahead_distance(g_rshd, ahead_dis);
//		for (; current_i < total_waypoints; current_i++)
//		{
//			for (int i = 0; i < 6; i++) 
//			{
//				move_joint[i] = exe_joint[current_i][i];
//			}
//			if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {}
//			else
//			{
//				for (int i = 0; i < 6; i++)
//				{
//					move_joint[i] = mp.start_joint_[i];
//				}
//				rs_move_joint(g_rshd, move_joint, true);
//				current_i = total_waypoints;
//				success = false;
//				break;
//			}
//		}
//
//		//夹爪松开
//		CutTargetStem(g_rshd, 2);
//		return success;
//	}
//}
// 
// 
// 
//采摘果梗(无碰撞检测)
//bool PickTargetStem(RSHD rshd, const Pos pos, const int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1)
//{
//	double target_pos[3] = { pos.x , pos.y , pos.z };	//机械臂基坐标系采摘点坐标
//	double ahead_dis = 0.020;							//提前到达距离
//	int result;
//	Motion_Plan mp;
//	bool success = true;
//
//	std::vector<std::vector<double>> exe_joint = mp.m_plan(target_pos, robot_direction, end_tool_rotate_angle, end_tool_rotate_angle_1);
//
//	if (exe_joint.size() == 0)
//	{
//		std::cerr << "no solution!" << std::endl;
//		success = false;
//		return success;
//	}
//	else
//	{
//		double move_joint[6];
//		int total_waypoints = exe_joint.size();
//		int halfway_index = total_waypoints / 2;
//		int current_i = 0;
//
//		result = rs_set_arrival_ahead_distance(g_rshd, ahead_dis);
//
//		//去程
//		for (; current_i <= halfway_index; current_i++)
//		{
//			for (int i = 0; i < 6; i++)
//			{
//				move_joint[i] = exe_joint[current_i][i];
//			}
//			if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {}
//			else
//			{
//				for (int i = 0; i < 6; i++)
//				{
//					move_joint[i] = mp.start_joint_[i];
//				}
//				rs_move_joint(g_rshd, move_joint, true);
//				current_i = total_waypoints;
//				success = false;
//				break;
//			}
//		}
//
//		//采摘
//		result = rs_set_no_arrival_ahead(g_rshd);
//		current_i--;
//		if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {}
//		else
//		{
//			for (int i = 0; i < 6; i++)
//			{
//				move_joint[i] = mp.start_joint_[i];
//			}
//			rs_move_joint(g_rshd, move_joint, true);
//			current_i = total_waypoints;
//			success = false;
//		}
//		current_i++;
//		CutTargetStem(g_rshd, 1);
//
//		//回程
//		result = rs_set_arrival_ahead_distance(g_rshd, ahead_dis);
//		for (; current_i < total_waypoints; current_i++)
//		{
//			for (int i = 0; i < 6; i++)
//			{
//				move_joint[i] = exe_joint[current_i][i];
//			}
//			if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {}
//			else
//			{
//				for (int i = 0; i < 6; i++)
//				{
//					move_joint[i] = mp.start_joint_[i];
//				}
//				rs_move_joint(g_rshd, move_joint, true);
//				current_i = total_waypoints;
//				success = false;
//				break;
//			}
//		}
//
//		//夹爪松开
//		CutTargetStem(g_rshd, 2);
//		return success;
//	}
//}
bool PickTargetStem(RSHD rshd, const Pos pos, const int robot_direction,
	double end_tool_rotate_angle, double end_tool_rotate_angle_1,
	Collision_Joint_Checker* path_checker, bool enable_path_check)
{
	double target_pos[3] = { pos.x, pos.y, pos.z };
	double ahead_dis = 0.020;

	Motion_Plan mp;

	// ======================================================================
	// 1. 生成轨迹
	// ======================================================================
	std::vector<std::vector<double>> exe_joint = mp.m_plan(
		target_pos,
		robot_direction,
		end_tool_rotate_angle,
		end_tool_rotate_angle_1
	);

	if (exe_joint.size() == 0) {
		std::cerr << " 运动规划失败：无解！" << std::endl;
		return false;
	}

	// ======================================================================
	// 2. 路径检查（碰撞 + 关节限制）
	// ======================================================================
	if (enable_path_check && path_checker != nullptr)
	{
		bool is_safe = path_checker->checkTrajectory(exe_joint, true);

		if (!is_safe)
		{
			std::cerr << "路径检查不通过，取消本次采摘！" << std::endl;
			return false;
		}

		std::cout << "路径检查通过，开始执行采摘！" << std::endl;
	}
	else
	{
		std::cout << "路径检查已禁用，直接执行采摘" << std::endl;
	}

	// ======================================================================
	// 3. 执行采摘动作
	// ======================================================================
	double move_joint[6];
	int total_waypoints = exe_joint.size();
	int halfway_index = total_waypoints / 2;
	int current_i = 0;
	bool success = true;

	rs_set_arrival_ahead_distance(g_rshd, ahead_dis);

	// 去程
	for (; current_i <= halfway_index; current_i++) {
		for (int i = 0; i < 6; i++) {
			move_joint[i] = exe_joint[current_i][i];
		}

		if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {
			// 成功
		}
		else {
			std::cerr << "去程轨迹执行失败，返回初始位置" << std::endl;
			for (int i = 0; i < 6; i++) {
				move_joint[i] = mp.start_joint_[i];
			}
			rs_move_joint(g_rshd, move_joint, true);
			return false;
		}
	}

	// 采摘点
	rs_set_no_arrival_ahead(g_rshd);
	current_i--;

	if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true)) {
		// 成功
	}
	else {
		std::cerr << "采摘点到达失败" << std::endl;
		for (int i = 0; i < 6; i++) {
			move_joint[i] = mp.start_joint_[i];
		}
		rs_move_joint(g_rshd, move_joint, true);
		return false;
	}
	current_i++;

	// 夹爪闭合
	CutTargetStem(g_rshd, 1);

	// 回程
	rs_set_arrival_ahead_distance(g_rshd, ahead_dis);
	for (; current_i < total_waypoints; current_i++) {
		for (int i = 0; i < 6; i++) {
			move_joint[i] = exe_joint[current_i][i];
		}

		if (RS_SUCC == rs_move_joint(g_rshd, move_joint, true))
		{
			// 成功
		}
		else
		{
			std::cerr << "回程轨迹执行失败" << std::endl;
			success = false;
			break;
		}
	}

	// 夹爪松开
	CutTargetStem(g_rshd, 2);

	std::cout << (success ? "采摘成功" : "采摘部分失败") << std::endl;
	return success;
}

