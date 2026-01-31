
#pragma once
#include <QWidget>
#include <QRegularExpressionValidator>
#include <QRegularExpression>
#include <QCoreApplication>
#include <QDir>
#include <QMessageBox>
#include <QObject>
#include <QThread>
#include "ui_QtDialog.h"  
#include "auboi5.h"
#include "L515.h"
#include "YOLOv11.h"
#include "DealWithResult.h"
#include "agv.h"
#include "agv_worker.h"
#include "thread_left_L515.h"
#include "thread_right_L515.h"
#include "thread_display.h"
#include "config.h"
#include "logging.h"
#include "thread_detection.h"
#include "auboi5_path_check.h"



class QtDialog : public QWidget
{
	Q_OBJECT

public:
	QtDialog(QWidget* parent = nullptr);
	~QtDialog();

private:
	Ui::QtDialog ui;

private slots:
	void SwitchPage();
	void ConnectTest();
	void Initialize();
	void GetSet();
	void EmergencyStop();
	void AutoPinkingStart();
	void To_right_or_left(qint8 command);
	void PinkTarget(qint8 command);
	void ChangeAGVForwardDirection();
	void ChangeAGVMovement();
	void SwitchPickingAGVRun();

	void onDetectionResult(DetectionResult result);
	void onNeedStopCar();
	void onNeedMoveCar();
	void onNeedPicking(DetectionResult result);

	void SwitchAutoPickingOnce();                     // 切换单次采摘模式[单次移动采摘]
	void ExecuteStepByStep();                         // 逐步执行采摘[单次移动采摘]

private:
	bool status = false;
	int Right_or_Left = 1;						//0：右侧采摘   1：左侧采摘
	bool Right_camera = false;
	bool Left_camera = false;
	int emergency_stop_mark = 0;
	volatile bool isPickingRunning = false;
	bool RobotPicking_T_or_F = true;
	bool enable_agv = false;                    //是否允许检测时AGV移动
	bool isAGVRunning = false;
	bool enable_path_check = true;                    // 是否启用路径检查
	int m_resume_detection_delay = 800;		      // 采摘结束之后 AGV启动与检测间隔时间


	/*************************单次移动采摘************************************/
	bool AutoPickingAGVRun_once = false;              // 单次采摘模式开关
	int m_picking_step_count = 0;                     // 剩余采摘步骤数（2*n）
	int m_current_picking_index = 0;                  // 当前采摘目标索引
	int m_current_step = 0;                           // 当前步骤（0=去程，1=回程）
	DetectionResult m_stored_result;                  // 存储检测到的目标结果
	std::vector<std::vector<double>> m_stored_trajectory; // 存储当前目标的完整轨迹
	/*************************单次移动采摘************************************/


	QThread* agv_thread;
	AGVWorker* agv_worker;

	thread_left_camera* left_camera_thread;
	thread_right_camera* right_camera_thread;

	YOLOv11* detector;
	Logger logger;
	DetectionResult current_result; // 当前检测结果

	DisplayThread* display_thread;

	// 检测线程
	QThread* detection_thread;
	DetectionWorker* detection_worker;

	Collision_Joint_Checker* path_checker;

signals:
	void agv_signals(string sign);
	void GetSignal(qint8 command);
};