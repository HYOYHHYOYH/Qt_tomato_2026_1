#pragma once
#include <string>
#include "rsdef.h"
#include "MotionPlan.h"
#include <Windows.h>
using namespace std;
#include "auboi5_path_check.h" 


#define ROBOT_PORT 8899                     //机械臂连接端口
#define M_PI 3.14159265358979323846

//全局变量声明
extern string g_robot_addr;                 //机械臂IP地址
extern double g_arm_joint_move_max_vel;     //机械臂关节运动最大速度
extern double g_arm_joint_move_max_acc;	    //机械臂关节运动最大加速度
extern double g_arm_end_move_max_vel;       //机械臂末端运动最大速度
extern double g_arm_end_max_acc;            //机械臂末端运动最加大速度
extern double g_origin_pose[6];				//机械臂初始位姿
extern RSHD g_rshd;							//机械臂控制上下文句柄



//连接机械臂		           （含:初始化机械臂控制库-->创建机械臂控制上下文句柄-->链接机械臂服务器）
bool AuboRobotLogin(RSHD& rshd, const char* addr, int port);


//启动机械臂                   （含:末端执行器动力学和运动学参数的设置、机械臂初始化参数设置、启动机械臂）
bool AuboRobotStartup(RSHD rshd);


//机械臂轴动至初始位置
bool AuboRobotJointToStart(RSHD rshd);


//机械臂轴动至初始位置 -->初始位置小范围轴动 -->轴动至初始位置
void AuboRobotTurnMoveTarget(RSHD rshd);


//初始化机械臂                 （含:连接机械臂、启动机械、初始化运动属性、机械臂轴动至初始位姿）
bool AuboRobotInitialize(RSHD& rshd, bool& status);


//夹剪果梗                     （含：末端执行器闭合、张开、复位）
void CutTargetStem(RSHD rshd, int signal);


//采摘果梗
//bool PickTargetStem(RSHD rshd, const Pos pos, const int flag, double end_tool_rotate_angle);
//采摘果梗
//bool PickTargetStem(RSHD rshd, const Pos pos, const int robot_direction, double end_tool_rotate_angle, double end_tool_rotate_angle_1, bool enable_collision_check = true);
//采摘果梗以及路径检查
bool PickTargetStem(RSHD rshd, const Pos pos, const int robot_direction, const int image_direction,
    double end_tool_rotate_angle, double end_tool_rotate_angle_1,
    Collision_Joint_Checker* path_checker = nullptr,  
    bool enable_path_check = true);