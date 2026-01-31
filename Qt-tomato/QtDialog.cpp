#include "QtDialog.h"

QtDialog::QtDialog(QWidget* parent) :
	QWidget(parent)
{
	ui.setupUi(this);

	// ============================================================================
	// 【重要】注册元类型，使 DetectionResult 可以跨线程传递
	// ============================================================================
	qRegisterMetaType<DetectionResult>("DetectionResult");
	qRegisterMetaType<std::string>("std::string");
	qRegisterMetaType<string>("string");

	QRegularExpressionValidator* pReg;  // 创建QRegularExpressionValidator指针，用于验证用户输入

	// ============================================================================
	// 路径检查器初始化
	// ============================================================================
	path_checker = new Collision_Joint_Checker();



	// ============================================================================
	// 线程初始化
	// ============================================================================
	agv_thread = new QThread(this);
	agv_worker = new AGVWorker();
	agv_worker->moveToThread(agv_thread);
	agv_thread->start();

	left_camera_thread = new thread_left_camera();
	right_camera_thread = new thread_right_camera();

	display_thread = new DisplayThread(ui.scrollArea_2, this);
	display_thread->start();

	// 检测线程初始化
	detection_thread = new QThread(this);
	detection_worker = nullptr; // 在 To_right_or_left 中创建

	// ============================================================================
	// UI 参数输入验证器设置
	// ============================================================================

	//轨道车移动速度  1-6999
	ui.lineEdit_CarVelocity->setText("1000");
	pReg = new QRegularExpressionValidator(QRegularExpression("^([1-9]\\d{0,2}|[1-6]\\d{3})$"), this);
	ui.lineEdit_CarVelocity->setValidator(pReg);

	//轨道车移动加速度  1-49999
	ui.lineEdit_CarACC->setText("10000");
	pReg = new QRegularExpressionValidator(QRegularExpression("^([1-4]\\d{4})|^([1-9]\\d{0,3})$"), this);
	ui.lineEdit_CarACC->setValidator(pReg);

	//机械臂初始位姿-关节1
	ui.lineEdit_Arm1->setText(QString::number(g_origin_pose[0] * 180 / M_PI, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^-?(175(\\.0{1,4})?|((1[0-6]\\d)|17[0-4]|\\d{1,2})(\\.\\d{1,4})?)$"), this);// -175到175
	ui.lineEdit_Arm1->setValidator(pReg);

	//机械臂初始位姿-关节2
	ui.lineEdit_Arm2->setText(QString::number(g_origin_pose[1] * 180 / M_PI, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^-?(175(\\.0{1,4})?|((1[0-6]\\d)|17[0-4]|\\d{1,2})(\\.\\d{1,4})?)$"), this);// -175到175
	ui.lineEdit_Arm2->setValidator(pReg);

	//机械臂初始位姿-关节3
	ui.lineEdit_Arm3->setText(QString::number(g_origin_pose[2] * 180 / M_PI, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^-?(175(\\.0{1,4})?|((1[0-6]\\d)|17[0-4]|\\d{1,2})(\\.\\d{1,4})?)$"), this);// -175到175
	ui.lineEdit_Arm3->setValidator(pReg);

	//机械臂初始位姿-关节4
	ui.lineEdit_Arm4->setText(QString::number(g_origin_pose[3] * 180 / M_PI, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^-?(175(\\.0{1,4})?|((1[0-6]\\d)|17[0-4]|\\d{1,2})(\\.\\d{1,4})?)$"), this);// -175到175
	ui.lineEdit_Arm4->setValidator(pReg);

	//机械臂初始位姿-关节5
	ui.lineEdit_Arm5->setText(QString::number(g_origin_pose[4] * 180 / M_PI, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^-?(175(\\.0{1,4})?|((1[0-6]\\d)|17[0-4]|\\d{1,2})(\\.\\d{1,4})?)$"), this);// -175到175
	ui.lineEdit_Arm5->setValidator(pReg);

	//机械臂初始位姿-关节6
	ui.lineEdit_Arm6->setText(QString::number(g_origin_pose[5] * 180 / M_PI, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^-?(175(\\.0{1,4})?|((1[0-6]\\d)|17[0-4]|\\d{1,2})(\\.\\d{1,4})?)$"), this);// -175到175
	ui.lineEdit_Arm6->setValidator(pReg);

	//机械臂关节最大速度
	ui.lineEdit_ArmJointVel->setText(QString::number(g_arm_joint_move_max_vel, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^?(180|([1-9]?[0-9]|1[0-7][0-9])(\\.\\d{1,4})?)$"), this);//限制输入：0到180
	ui.lineEdit_ArmJointVel->setValidator(pReg);

	//机械臂关节最大加速度
	ui.lineEdit_ArmJointACC->setText(QString::number(g_arm_joint_move_max_acc, 'f', 2));
	pReg = new QRegularExpressionValidator(QRegularExpression("^?(180|([1-9]?[0-9]|1[0-7][0-9])(\\.\\d{1,4})?)$"), this);//限制输入：0到180
	ui.lineEdit_ArmJointACC->setValidator(pReg);

	//机械臂末端最大速度
	ui.lineEdit_ArmEndVel->setText(QString::number(g_arm_end_move_max_vel));//显示数值
	pReg = new QRegularExpressionValidator(QRegularExpression("^(1[0-1]\\d{2})|^([1-9]\\d{0,2})$"), this);//限制输入：0到1199
	ui.lineEdit_ArmEndVel->setValidator(pReg);

	//机械臂末端最大加速度
	ui.lineEdit_ArmEndACC->setText(QString::number(g_arm_end_max_acc));//显示数值
	pReg = new QRegularExpressionValidator(QRegularExpression("^(1[0-1]\\d{2})|^([1-9]\\d{0,2})$"), this);//限制输入：0到1199
	ui.lineEdit_ArmEndACC->setValidator(pReg);

	//右手眼关系矩阵
	ui.lineEdit_IToA11->setText(QString::number(g_right_eye_to_hand_relation_[0][0], 'f', 10));
	ui.lineEdit_IToA12->setText(QString::number(g_right_eye_to_hand_relation_[0][1], 'f', 10));
	ui.lineEdit_IToA13->setText(QString::number(g_right_eye_to_hand_relation_[0][2], 'f', 10));
	ui.lineEdit_IToA14->setText(QString::number(g_right_eye_to_hand_relation_[0][3], 'f', 10));
	ui.lineEdit_IToA21->setText(QString::number(g_right_eye_to_hand_relation_[1][0], 'f', 10));
	ui.lineEdit_IToA22->setText(QString::number(g_right_eye_to_hand_relation_[1][1], 'f', 10));
	ui.lineEdit_IToA23->setText(QString::number(g_right_eye_to_hand_relation_[1][2], 'f', 10));
	ui.lineEdit_IToA24->setText(QString::number(g_right_eye_to_hand_relation_[1][3], 'f', 10));
	ui.lineEdit_IToA31->setText(QString::number(g_right_eye_to_hand_relation_[2][0], 'f', 10));
	ui.lineEdit_IToA32->setText(QString::number(g_right_eye_to_hand_relation_[2][1], 'f', 10));
	ui.lineEdit_IToA33->setText(QString::number(g_right_eye_to_hand_relation_[2][2], 'f', 10));
	ui.lineEdit_IToA34->setText(QString::number(g_right_eye_to_hand_relation_[2][3], 'f', 10));
	ui.lineEdit_IToA41->setText(QString::number(g_right_eye_to_hand_relation_[3][0], 'f', 10));
	ui.lineEdit_IToA42->setText(QString::number(g_right_eye_to_hand_relation_[3][1], 'f', 10));
	ui.lineEdit_IToA43->setText(QString::number(g_right_eye_to_hand_relation_[3][2], 'f', 10));
	ui.lineEdit_IToA44->setText(QString::number(g_right_eye_to_hand_relation_[3][3], 'f', 10));

	//左手眼关系矩阵
	ui.lineEdit_IToA11_3->setText(QString::number(g_left_eye_to_hand_relation_[0][0], 'f', 10));
	ui.lineEdit_IToA12_3->setText(QString::number(g_left_eye_to_hand_relation_[0][1], 'f', 10));
	ui.lineEdit_IToA13_3->setText(QString::number(g_left_eye_to_hand_relation_[0][2], 'f', 10));
	ui.lineEdit_IToA14_3->setText(QString::number(g_left_eye_to_hand_relation_[0][3], 'f', 10));
	ui.lineEdit_IToA21_3->setText(QString::number(g_left_eye_to_hand_relation_[1][0], 'f', 10));
	ui.lineEdit_IToA22_3->setText(QString::number(g_left_eye_to_hand_relation_[1][1], 'f', 10));
	ui.lineEdit_IToA23_3->setText(QString::number(g_left_eye_to_hand_relation_[1][2], 'f', 10));
	ui.lineEdit_IToA24_3->setText(QString::number(g_left_eye_to_hand_relation_[1][3], 'f', 10));
	ui.lineEdit_IToA31_3->setText(QString::number(g_left_eye_to_hand_relation_[2][0], 'f', 10));
	ui.lineEdit_IToA32_3->setText(QString::number(g_left_eye_to_hand_relation_[2][1], 'f', 10));
	ui.lineEdit_IToA33_3->setText(QString::number(g_left_eye_to_hand_relation_[2][2], 'f', 10));
	ui.lineEdit_IToA34_3->setText(QString::number(g_left_eye_to_hand_relation_[2][3], 'f', 10));
	ui.lineEdit_IToA41_3->setText(QString::number(g_left_eye_to_hand_relation_[3][0], 'f', 10));
	ui.lineEdit_IToA42_3->setText(QString::number(g_left_eye_to_hand_relation_[3][1], 'f', 10));
	ui.lineEdit_IToA43_3->setText(QString::number(g_left_eye_to_hand_relation_[3][2], 'f', 10));
	ui.lineEdit_IToA44_3->setText(QString::number(g_left_eye_to_hand_relation_[3][3], 'f', 10));

	//机械臂IP地址
	ui.lineEdit_ArmIP->setText(QString::fromStdString(g_robot_addr));
	pReg = new QRegularExpressionValidator(QRegularExpression("^(((25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\\.){3}(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]))$"));  //xxx.xxx.xxx.xxx
	ui.lineEdit_ArmIP->setValidator(pReg);

	//轨道车IP地址（貌似没有用）
	ui.lineEdit_CarIP->setText(QString::fromStdString(g_car_addr));
	pReg = new QRegularExpressionValidator(QRegularExpression("^(((25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\\.){3}(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]))$"));  //xxx.xxx.xxx.xxx
	ui.lineEdit_CarIP->setValidator(pReg);

	// ============================================================================
	// 信号槽连接 - 参数编辑
	// ============================================================================

	//机械臂初始姿态编辑 -> 参数更新
	connect(ui.lineEdit_Arm1, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_Arm2, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_Arm3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_Arm4, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_Arm5, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_Arm6, &QLineEdit::editingFinished, this, &QtDialog::GetSet);

	//机械臂运动参数编辑 -> 参数更新
	connect(ui.lineEdit_ArmJointVel, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_ArmJointACC, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_ArmEndVel, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_ArmEndACC, &QLineEdit::editingFinished, this, &QtDialog::GetSet);

	//右手眼关系矩阵编辑 -> 参数更新
	connect(ui.lineEdit_IToA11, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA12, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA13, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA14, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA21, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA22, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA23, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA24, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA31, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA32, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA33, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA34, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA41, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA42, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA43, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA44, &QLineEdit::editingFinished, this, &QtDialog::GetSet);

	//左手眼关系矩阵编辑 -> 参数更新
	connect(ui.lineEdit_IToA11_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA12_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA13_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA14_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA21_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA22_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA23_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA24_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA31_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA32_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA33_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA34_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA41_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA42_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA43_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);
	connect(ui.lineEdit_IToA44_3, &QLineEdit::editingFinished, this, &QtDialog::GetSet);

	//机械臂IP地址编辑 -> 参数更新
	connect(ui.lineEdit_CarIP, &QLineEdit::editingFinished, this, &QtDialog::GetSet);

	//轨道车IP地址编辑 -> 参数更新
	connect(ui.lineEdit_ArmIP, &QLineEdit::textEdited, this, &QtDialog::GetSet);

	// ============================================================================
	// 信号槽连接 - 界面切换
	// ============================================================================

	//初始化界面   Qt::UniqueConnection是为了避免重复连接,其实也可以不用
	connect(ui.pushButton_Initialize, &QPushButton::clicked, this, &QtDialog::SwitchPage, Qt::UniqueConnection);

	//自动采摘界面
	connect(ui.pushButton_Automatic, &QPushButton::clicked, this, &QtDialog::SwitchPage, Qt::UniqueConnection);

	//初始化界面返回
	connect(ui.pushButton_IReturn, &QPushButton::clicked, this, &QtDialog::SwitchPage, Qt::UniqueConnection);

	//自动采摘界面返回
	connect(ui.pushButton_AReturn, &QPushButton::clicked, this, &QtDialog::SwitchPage, Qt::UniqueConnection);

	//标定界面
	connect(ui.pushButton_HandEyeCalibration, &QPushButton::clicked, this, &QtDialog::SwitchPage, Qt::UniqueConnection);

	//标定界面返回
	connect(ui.pushButton_IReturn_Calibrate, &QPushButton::clicked, this, &QtDialog::SwitchPage, Qt::UniqueConnection);

	// ============================================================================
	// 信号槽连接 - 功能按钮
	// ============================================================================

	//连接测试
	connect(ui.pushButton_ConnectTest, &QPushButton::clicked, this, &QtDialog::ConnectTest);

	//初始化
	connect(ui.pushButton_SysInitialize, &QPushButton::clicked, this, &QtDialog::Initialize);

	//急停操作
	connect(ui.pushButton_EmergencyStop, &QPushButton::clicked, this, &QtDialog::EmergencyStop, Qt::UniqueConnection);

	//自动采摘-开始
	connect(ui.pushButton_Start, &QPushButton::clicked, this, &QtDialog::AutoPinkingStart, Qt::UniqueConnection);

	//自动采摘-结束
	connect(ui.pushButton_Finish, &QPushButton::clicked, this, &QtDialog::AutoPinkingStart, Qt::UniqueConnection);

	//AGV运动方向切换
	connect(ui.pushButton_ChangeAGVForwardDriection, &QPushButton::clicked, this, &QtDialog::ChangeAGVForwardDirection);

	//手动AGV运动
	connect(ui.pushButton_AGVStop, &QPushButton::clicked, this, &QtDialog::ChangeAGVMovement);

	//选择检测时AGV是否移动
	connect(ui.pushButton_PickingAGVRun, &QPushButton::clicked, this, &QtDialog::SwitchPickingAGVRun);

	// ============================================================================
	// 信号槽连接 - AGV控制
	// ============================================================================

	//AGV控制信号连接	参数1：发送者对象、参数2：信号的成员函数指针、参数3：接收者对象、参数4：槽函数的成员函数指针、参数5：连接类型（跨线程必须用 Queued）
	connect(this, &QtDialog::agv_signals, agv_worker, &AGVWorker::runwork, Qt::QueuedConnection);

	// ============================================================================
	// 信号槽连接 - 内部信号
	// ============================================================================

	//左右采摘选择
	connect(this, &QtDialog::GetSignal, this, &QtDialog::To_right_or_left, Qt::UniqueConnection);

	//采摘动作 
	connect(this, &QtDialog::GetSignal, this, &QtDialog::PinkTarget, Qt::UniqueConnection);

	//单次采摘模式切换
	connect(ui.pushButton_AutoPickingAGVRun_once, &QPushButton::clicked,
		this, &QtDialog::SwitchAutoPickingOnce);

	//单次采摘路径逐步执行
	connect(ui.pushButton_StopForTest, &QPushButton::clicked,
		this, &QtDialog::ExecuteStepByStep);
}


QtDialog::~QtDialog()
{
	if (agv_thread && agv_thread->isRunning())
	{
		emit agv_signals("CarStop");
		agv_thread->quit();
		agv_thread->wait();
	}
	delete agv_worker;
	agv_worker = nullptr;
	agv_thread = nullptr;

	if (detector != nullptr)
	{
		delete detector;
		detector = nullptr;
	}
	if (display_thread)
	{
		display_thread->stopThread();
		delete display_thread;
		display_thread = nullptr;
	}
	if (path_checker)
	{
		delete path_checker;
		path_checker = nullptr;
	}
}


//功能选择
void QtDialog::SwitchPage()
{
	QPushButton* button = qobject_cast<QPushButton*>(sender());                 //获取发送信号的对象
	if (button == ui.pushButton_Initialize)
	{
		ui.stackedWidget->setCurrentIndex(1);
	}
	else if (button == ui.pushButton_Automatic)
	{
		ui.stackedWidget->setCurrentIndex(2);
	}
	else if (button == ui.pushButton_IReturn)
	{
		ui.stackedWidget->setCurrentIndex(0);
	}
	else if (button == ui.pushButton_AReturn)
	{
		ui.stackedWidget->setCurrentIndex(0);
	}
	else if (button == ui.pushButton_HandEyeCalibration)
	{
		ui.stackedWidget->setCurrentIndex(3);
	}
	else if (button == ui.pushButton_IReturn_Calibrate)
	{
		ui.stackedWidget->setCurrentIndex(1);
	}
}



//连接测试
void QtDialog::ConnectTest()
{
	ui.textBrowser_Initialize->insertPlainText(QStringLiteral("正在连接中……\n"));
	qApp->processEvents();		//qApp：是指当前应用程序的实例		qApp->processEvents：强制处理当前事件队列中的所有待处理事件[立即更新]

	//右相机连接测试
	if (!Right515ConnectTest())
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("右相机连接成功……\n"));
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("右相机连接失败……\n"));
	}
	qApp->processEvents();

	//左相机连接测试
	if (!Left515ConnectTest())
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("左相机连接成功……\n"));
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("左相机连接失败……\n"));
	}
	qApp->processEvents();

	// 机械臂连接测试
	rs_get_login_status(g_rshd, &status);
	if (!status)
	{
		if (AuboRobotLogin(g_rshd, g_robot_addr.c_str(), ROBOT_PORT))
		{
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("机械臂连接成功……\n"));
		}
		else
		{
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("机械臂连接失败……\n"));
		}
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("机械臂已连接，无需重复连接……\n"));
	}
	qApp->processEvents();

	//轨道车连接测试  貌似不需要
}



//初始化-小车移动一段距离
void QtDialog::Initialize()
{
	ui.textBrowser_Initialize->insertPlainText(QStringLiteral("初始化开始……\n"));
	qApp->processEvents();

	//右相机初始化
	if (!Right515ConnectTest())
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("右相机初始化成功……\n"));
		cout << "右相机初始化成功" << endl;
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("右相机初始化失败……\n"));
		cout << "右相机初始化失败" << endl;
	}
	qApp->processEvents();

	//左相机初始化
	if (!Left515ConnectTest())
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("左相机初始化成功……\n"));
		cout << "左相机初始化成功" << endl;
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("左相机初始化失败……\n"));
		cout << "左相机初始化失败" << endl;
	}
	qApp->processEvents();

	//机械臂初始化及末端执行器复位
	if (AuboRobotInitialize(g_rshd, status))
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("机械臂初始化成功……\n"));
		CutTargetStem(g_rshd, 3);  // 末端执行器复位
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("机械臂初始化失败……\n"));
	}
	qApp->processEvents();

	//检测-分割模型初始化
	if (detector == nullptr)
	{
		cout << "分割-检测-深度模型开始初始化" << endl;

		QString baseDir = QCoreApplication::applicationDirPath();
		std::string base_dir = baseDir.toStdString();
		std::string real_engine_path = base_dir + engine_path;
		std::string real_depth_path = base_dir + depth_engine_path;

		detector = new YOLOv11(real_engine_path, real_depth_path, logger);

		if (detector->is_initialized)
		{
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("检测模型初始化成功……\n"));
			cout << "分割-检测-深度模型初始化成功" << endl;
		}
		else
		{
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("检测模型初始化失败……\n"));
			cout << "分割-检测-深度模型初始化失败" << endl;
		}
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("检测模型早已初始化……\n"));
	}
	ui.textBrowser_Initialize->moveCursor(QTextCursor::End);
	qApp->processEvents();

	//轨道车初始化
	ui.textBrowser_Initialize->insertPlainText(QStringLiteral("开始轨道车初始化……\n"));
	cout << "========== 开始轨道车初始化 ==========" << endl;
	qApp->processEvents();

	if (agv.is_serial_open())
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("轨道车串口已打开，先关闭……\n"));
		cout << "轨道车串口已打开，先关闭" << endl;
		agv.serial_close();
		Sleep(500);
		qApp->processEvents();
	}

	// 尝试打开串口
	if (!agv.serial_open(_T("COM1"), 115200))
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✗ 轨道车串口打开失败……\n"));
		cout << "轨道车串口打开失败" << endl;
		qApp->processEvents();
	}
	else
	{
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✓ 轨道车串口打开成功，开始测试通信……\n"));
		cout << "轨道车串口打开成功" << endl;
		qApp->processEvents();

		bool success = false;
		int max_attempts = 3;
		int attempt = 0;

		// 清空串口缓冲区
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("清空串口缓冲区……\n"));
		cout << "清空串口缓冲区" << endl;
		qApp->processEvents();

		unsigned char dummy_buffer[256];
		int clear_count = 0;
		while (agv.serial_read(dummy_buffer, sizeof(dummy_buffer)) > 0 && clear_count < 10)
		{
			clear_count++;
			Sleep(10);
		}
		cout << "清空缓冲区完成，清理了 " << clear_count << " 次" << endl;
		ui.textBrowser_Initialize->insertPlainText(
			QStringLiteral("缓冲区清理完成 (") +
			QString::number(clear_count) +
			QStringLiteral(" 次)\n"));
		qApp->processEvents();

		// 尝试读取小车状态
		while (attempt < max_attempts && !success)
		{
			ui.textBrowser_Initialize->insertPlainText(
				QStringLiteral("---------- 尝试 ") +
				QString::number(attempt + 1) +
				QStringLiteral("/") +
				QString::number(max_attempts) +
				QStringLiteral(" ----------\n"));
			cout << "========== 尝试 " << (attempt + 1) << "/" << max_attempts << " ==========" << endl;
			qApp->processEvents();

			// 发送停止命令
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("发送停止命令……\n"));
			cout << "发送停止命令" << endl;
			qApp->processEvents();

			agv.agv_control(1, 0, 0, 1);
			if (!agv.send_data())
			{
				ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✗ 发送命令失败！\n"));
				cout << "✗ 发送命令失败" << endl;
				qApp->processEvents();
				attempt++;
				continue;
			}

			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✓ 命令已发送，等待响应……\n"));
			cout << "✓ 命令已发送，等待响应" << endl;
			qApp->processEvents();

			Sleep(100);  // 等待小车响应

			// 读取返回数据
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("读取数据中……\n"));
			cout << "开始读取数据..." << endl;
			qApp->processEvents();

			memset(ReturnRobotData.data, 0, sizeof(ReturnRobotData.data));  // 清空接收缓冲区
			int bytesRead = agv.serial_read(ReturnRobotData.data, sizeof(ReturnRobotData.data));

			ui.textBrowser_Initialize->insertPlainText(
				QStringLiteral("读取完成，收到 ") +
				QString::number(bytesRead) +
				QStringLiteral(" 字节\n"));
			cout << "读取完成，收到字节数: " << bytesRead << endl;
			qApp->processEvents();

			if (bytesRead > 0)
			{
				// 打印接收到的数据
				cout << "接收数据 (HEX): ";
				QString hexStr = "数据: ";
				for (int i = 0; i < bytesRead && i < 22; i++)
				{
					printf("%02X ", ReturnRobotData.data[i]);
					hexStr += QString("%1 ").arg(ReturnRobotData.data[i], 2, 16, QChar('0')).toUpper();
				}
				cout << endl;
				ui.textBrowser_Initialize->insertPlainText(hexStr + "\n");
				qApp->processEvents();

				// 验证帧头
				if (bytesRead >= 2 &&
					ReturnRobotData.prot.header1 == 0xDE &&
					ReturnRobotData.prot.header2 == 0xED)
				{
					ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✓✓✓ 轨道车初始化成功！✓✓✓\n"));
					cout << "========== 轨道车初始化成功 ==========" << endl;
					success = true;
					break;
				}
				else
				{
					ui.textBrowser_Initialize->insertPlainText(
						QStringLiteral("✗ 帧头错误 (期望:DE ED, 实际:") +
						QString("%1 %2").arg(ReturnRobotData.prot.header1, 2, 16, QChar('0'))
						.arg(ReturnRobotData.prot.header2, 2, 16, QChar('0')).toUpper() +
						QStringLiteral(")\n"));
					cout << "✗ 帧头不正确" << endl;
				}
			}
			else if (bytesRead == 0)
			{
				ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✗ 超时：未收到数据\n"));
				cout << "超时：未收到数据" << endl;
			}
			else
			{
				ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✗ 读取错误\n"));
				cout << "读取错误，bytesRead = " << bytesRead << endl;
			}

			attempt++;
			if (!success && attempt < max_attempts)
			{
				ui.textBrowser_Initialize->insertPlainText(QStringLiteral("等待后重试……\n"));
				Sleep(300);
			}
			qApp->processEvents();
		}

		if (success)
		{
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("\n========== 测试底盘移动 ==========\n"));
			cout << "========== 测试底盘移动 ==========" << endl;
			qApp->processEvents();

			// 发送前进命令
			agv.agv_control(0, 75, 0, 1);
			agv.send_data();
			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("发送前进命令……\n"));
			qApp->processEvents();

			Sleep(500);  // 等待启动

			// 持续发送命令并移动指定时间
			int move_duration_ms = 3000;  // 期望移动3秒
			int elapsed = 0;
			int interval = 100;  // 每100ms发送一次命令

			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("底盘移动中……\n"));

			while (elapsed < move_duration_ms)
			{
				agv.agv_control(0, 75, 0, 1);  // 持续发送前进命令
				agv.send_data();
				Sleep(interval);
				elapsed += interval;

				// 可选：显示进度
				if (elapsed % 1000 == 0)
				{
					cout << "已移动 " << elapsed / 1000 << " 秒" << endl;
				}
			}

			// 发送停止命令
			// 发送停止命令（连续发3次，确保底盘一定能收到）
			for (int i = 0; i < 3; i++) {
				agv.agv_control(1, 0, 0, 1);
				agv.send_data();
				Sleep(50);
			}


			ui.textBrowser_Initialize->insertPlainText(QStringLiteral("✓ 底盘移动测试完成！\n"));
			cout << "✓ 底盘移动完成，实际移动时间: " << move_duration_ms << "ms" << endl;
			qApp->processEvents();
		}

		if (!success)
		{
			ui.textBrowser_Initialize->insertPlainText(
				QStringLiteral("轨道车初始化失败：") +
				QString::number(max_attempts) +
				QStringLiteral(" 次尝试均未成功 ✗✗✗\n"));
			cout << "========== 轨道车初始化失败 ==========" << endl;
		}

		// 关闭串口
		agv.serial_close();
		ui.textBrowser_Initialize->insertPlainText(QStringLiteral("轨道车串口已关闭\n"));
		cout << "轨道车串口已关闭" << endl;
		qApp->processEvents();
	}

	ui.textBrowser_Initialize->insertPlainText(QStringLiteral("\n========== 所有初始化完成 ==========\n"));
	ui.textBrowser_Initialize->moveCursor(QTextCursor::End);
	qApp->processEvents();
}



//获取输入并更新参数
void QtDialog::GetSet()
{
	QObject* sender = QObject::sender();

	//机械臂初始位姿更新与显示
	if (sender == ui.lineEdit_Arm1 || sender == ui.lineEdit_Arm2 || sender == ui.lineEdit_Arm3 ||
		sender == ui.lineEdit_Arm4 || sender == ui.lineEdit_Arm5 || sender == ui.lineEdit_Arm6)
	{
		g_origin_pose[0] = ui.lineEdit_Arm1->text().toDouble() / 180.0 * M_PI;
		g_origin_pose[1] = ui.lineEdit_Arm2->text().toDouble() / 180.0 * M_PI;
		g_origin_pose[2] = ui.lineEdit_Arm3->text().toDouble() / 180.0 * M_PI;
		g_origin_pose[3] = ui.lineEdit_Arm4->text().toDouble() / 180.0 * M_PI;
		g_origin_pose[4] = ui.lineEdit_Arm5->text().toDouble() / 180.0 * M_PI;
		g_origin_pose[5] = ui.lineEdit_Arm6->text().toDouble() / 180.0 * M_PI;

		ui.textBrowser_Initialize->append(QStringLiteral("机械臂初始位姿(deg)：[")
			+ ui.lineEdit_Arm1->text() + ","
			+ ui.lineEdit_Arm2->text() + ","
			+ ui.lineEdit_Arm3->text() + ","
			+ ui.lineEdit_Arm4->text() + ","
			+ ui.lineEdit_Arm5->text() + ","
			+ ui.lineEdit_Arm6->text() + "]");
	}

	//机械臂运动参数更新与显示
	else if (sender == ui.lineEdit_ArmJointVel || sender == ui.lineEdit_ArmJointACC ||
		sender == ui.lineEdit_ArmEndVel || sender == ui.lineEdit_ArmEndACC)
	{
		g_arm_joint_move_max_vel = ui.lineEdit_ArmJointVel->text().toDouble();
		g_arm_joint_move_max_acc = ui.lineEdit_ArmJointACC->text().toDouble();
		g_arm_end_move_max_vel = ui.lineEdit_ArmEndVel->text().toDouble();
		g_arm_end_max_acc = ui.lineEdit_ArmEndACC->text().toDouble();

		ui.textBrowser_Initialize->append(QStringLiteral("机械臂关节运动最大速度：") + QString::number(g_arm_joint_move_max_vel, 'f', 2) + " deg/s");
		ui.textBrowser_Initialize->append(QStringLiteral("机械臂关节运动最大加速度：") + QString::number(g_arm_joint_move_max_acc, 'f', 2) + " deg/s²");
		ui.textBrowser_Initialize->append(QStringLiteral("机械臂末端运动最大速度：") + QString::number(g_arm_end_move_max_vel) + " mm/s");
		ui.textBrowser_Initialize->append(QStringLiteral("机械臂末端运动最大加速度：") + QString::number(g_arm_end_max_acc) + " mm/s²");
	}

	//右手眼关系矩阵更新与显示
	else if (sender == ui.lineEdit_IToA11 || sender == ui.lineEdit_IToA12 || sender == ui.lineEdit_IToA13 ||
		sender == ui.lineEdit_IToA14 || sender == ui.lineEdit_IToA21 || sender == ui.lineEdit_IToA22 ||
		sender == ui.lineEdit_IToA23 || sender == ui.lineEdit_IToA24 || sender == ui.lineEdit_IToA31 ||
		sender == ui.lineEdit_IToA32 || sender == ui.lineEdit_IToA33 || sender == ui.lineEdit_IToA34 ||
		sender == ui.lineEdit_IToA41 || sender == ui.lineEdit_IToA42 || sender == ui.lineEdit_IToA43 ||
		sender == ui.lineEdit_IToA44)
	{
		g_right_eye_to_hand_relation_[0][0] = ui.lineEdit_IToA11->text().toDouble();
		g_right_eye_to_hand_relation_[0][1] = ui.lineEdit_IToA12->text().toDouble();
		g_right_eye_to_hand_relation_[0][2] = ui.lineEdit_IToA13->text().toDouble();
		g_right_eye_to_hand_relation_[0][3] = ui.lineEdit_IToA14->text().toDouble();
		g_right_eye_to_hand_relation_[1][0] = ui.lineEdit_IToA21->text().toDouble();
		g_right_eye_to_hand_relation_[1][1] = ui.lineEdit_IToA22->text().toDouble();
		g_right_eye_to_hand_relation_[1][2] = ui.lineEdit_IToA23->text().toDouble();
		g_right_eye_to_hand_relation_[1][3] = ui.lineEdit_IToA24->text().toDouble();
		g_right_eye_to_hand_relation_[2][0] = ui.lineEdit_IToA31->text().toDouble();
		g_right_eye_to_hand_relation_[2][1] = ui.lineEdit_IToA32->text().toDouble();
		g_right_eye_to_hand_relation_[2][2] = ui.lineEdit_IToA33->text().toDouble();
		g_right_eye_to_hand_relation_[2][3] = ui.lineEdit_IToA34->text().toDouble();
		g_right_eye_to_hand_relation_[3][0] = ui.lineEdit_IToA41->text().toDouble();
		g_right_eye_to_hand_relation_[3][1] = ui.lineEdit_IToA42->text().toDouble();
		g_right_eye_to_hand_relation_[3][2] = ui.lineEdit_IToA43->text().toDouble();
		g_right_eye_to_hand_relation_[3][3] = ui.lineEdit_IToA44->text().toDouble();

		ui.textBrowser_Initialize->append(QStringLiteral("右手眼关系矩阵：["));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_right_eye_to_hand_relation_[0][0], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[0][1], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[0][2], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[0][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_right_eye_to_hand_relation_[1][0], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[1][1], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[1][2], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[1][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_right_eye_to_hand_relation_[2][0], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[2][1], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[2][2], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[2][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_right_eye_to_hand_relation_[3][0], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[3][1], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[3][2], 0, 'f', 5)
			.arg(g_right_eye_to_hand_relation_[3][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("]");
	}

	//左手眼关系矩阵更新与显示
	else if (sender == ui.lineEdit_IToA11_3 || sender == ui.lineEdit_IToA12_3 || sender == ui.lineEdit_IToA13_3 ||
		sender == ui.lineEdit_IToA14_3 || sender == ui.lineEdit_IToA21_3 || sender == ui.lineEdit_IToA22_3 ||
		sender == ui.lineEdit_IToA23_3 || sender == ui.lineEdit_IToA24_3 || sender == ui.lineEdit_IToA31_3 ||
		sender == ui.lineEdit_IToA32_3 || sender == ui.lineEdit_IToA33_3 || sender == ui.lineEdit_IToA34_3 ||
		sender == ui.lineEdit_IToA41_3 || sender == ui.lineEdit_IToA42_3 || sender == ui.lineEdit_IToA43_3 ||
		sender == ui.lineEdit_IToA44_3)
	{
		g_left_eye_to_hand_relation_[0][0] = ui.lineEdit_IToA11_3->text().toDouble();
		g_left_eye_to_hand_relation_[0][1] = ui.lineEdit_IToA12_3->text().toDouble();
		g_left_eye_to_hand_relation_[0][2] = ui.lineEdit_IToA13_3->text().toDouble();
		g_left_eye_to_hand_relation_[0][3] = ui.lineEdit_IToA14_3->text().toDouble();
		g_left_eye_to_hand_relation_[1][0] = ui.lineEdit_IToA21_3->text().toDouble();
		g_left_eye_to_hand_relation_[1][1] = ui.lineEdit_IToA22_3->text().toDouble();
		g_left_eye_to_hand_relation_[1][2] = ui.lineEdit_IToA23_3->text().toDouble();
		g_left_eye_to_hand_relation_[1][3] = ui.lineEdit_IToA24_3->text().toDouble();
		g_left_eye_to_hand_relation_[2][0] = ui.lineEdit_IToA31_3->text().toDouble();
		g_left_eye_to_hand_relation_[2][1] = ui.lineEdit_IToA32_3->text().toDouble();
		g_left_eye_to_hand_relation_[2][2] = ui.lineEdit_IToA33_3->text().toDouble();
		g_left_eye_to_hand_relation_[2][3] = ui.lineEdit_IToA34_3->text().toDouble();
		g_left_eye_to_hand_relation_[3][0] = ui.lineEdit_IToA41_3->text().toDouble();
		g_left_eye_to_hand_relation_[3][1] = ui.lineEdit_IToA42_3->text().toDouble();
		g_left_eye_to_hand_relation_[3][2] = ui.lineEdit_IToA43_3->text().toDouble();
		g_left_eye_to_hand_relation_[3][3] = ui.lineEdit_IToA44_3->text().toDouble();

		ui.textBrowser_Initialize->append(QStringLiteral("左手眼关系矩阵：["));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_left_eye_to_hand_relation_[0][0], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[0][1], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[0][2], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[0][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_left_eye_to_hand_relation_[1][0], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[1][1], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[1][2], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[1][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_left_eye_to_hand_relation_[2][0], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[2][1], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[2][2], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[2][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("               " + QString("%1,%2,%3,%4")
			.arg(g_left_eye_to_hand_relation_[3][0], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[3][1], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[3][2], 0, 'f', 5)
			.arg(g_left_eye_to_hand_relation_[3][3], 0, 'f', 5));
		ui.textBrowser_Initialize->append("]");
	}

	//IP 地址更新与显示
	else if (sender == ui.lineEdit_ArmIP)
	{
		g_robot_addr = ui.lineEdit_ArmIP->text().toStdString();
		ui.textBrowser_Initialize->append(QStringLiteral("机械臂IP：") + ui.lineEdit_ArmIP->text());
	}
	else if (sender == ui.lineEdit_CarIP)
	{
		g_car_addr = ui.lineEdit_CarIP->text().toStdString();
		ui.textBrowser_Initialize->append(QStringLiteral("轨道车IP：") + ui.lineEdit_CarIP->text());
	}

	ui.textBrowser_Initialize->moveCursor(QTextCursor::End);
}


void QtDialog::EmergencyStop()
{
	emergency_stop_mark += 1;
	if (emergency_stop_mark % 2 == 1)
	{
		// ============================================================================
		// 机械臂急停
		// ============================================================================
		if (RS_SUCC == rs_robot_shutdown(g_rshd))
		{
			ui.pushButton_EmergencyStop->setStyleSheet("QPushButton{background-color:rgb(255,0,0);color: black}");
			QMessageBox::critical(this, QStringLiteral("机械臂急停操作"), QStringLiteral("机械臂急停中……"));
		}
		else
		{
			ui.pushButton_EmergencyStop->setStyleSheet("QPushButton{background-color:rgb(255,0,0);color: black}");
			QMessageBox::critical(this, QStringLiteral("机械臂急停操作"), QStringLiteral("机械臂急停失败……"));
		}

		// ============================================================================
		// AGV急停
		// ============================================================================
		if (enable_agv && agv_thread && agv_thread->isRunning())
		{
			if (agv.is_serial_open())
			{
				emit agv_signals("CarStop");
				ui.pushButton_EmergencyStop->setStyleSheet("QPushButton{background-color:rgb(255,0,0);color: black}");
				QMessageBox::critical(this, QStringLiteral("AGV急停操作"), QStringLiteral("AGV急停中……"));
			}
			else
			{
				ui.pushButton_EmergencyStop->setStyleSheet("QPushButton{background-color:rgb(255,0,0);color: black}");
				QMessageBox::critical(this, QStringLiteral("AGV急停操作"), QStringLiteral("AGV急停失败……"));
			}
		}

		// ============================================================================
		// 停止检测线程（新增）
		// ============================================================================
		if (detection_worker)
		{
			detection_worker->stopDetection();
			ui.textBrowser_IdentifyInfo->append(QStringLiteral("检测线程已停止"));
		}

		// ============================================================================
		// 设置全局标记，防止采摘循环继续向下执行
		// ============================================================================
		isPickingRunning = false;
		// 注意：auto_pinking 和 is_detecting 已经不存在，由 detection_worker 管理

		if (AutoPickingAGVRun_once)
		{
			m_picking_step_count = 0;
			m_current_picking_index = 0;
			m_current_step = 0;
			m_stored_trajectory.clear();
			m_stored_result = DetectionResult();

			ui.pushButton_StopForTest->setEnabled(false);
			ui.pushButton_StopForTest->setText("0");
			ui.pushButton_StopForTest->setStyleSheet("");
		}

		// ============================================================================
		// 更新UI状态（新增）
		// ============================================================================
		ui.pushButton_Start->setText(QStringLiteral("开始"));
		ui.pushButton_Start->setEnabled(true);

		ui.textBrowser_IdentifyInfo->append(QStringLiteral("========== 系统已急停 =========="));
		ui.textBrowser_IdentifyInfo->moveCursor(QTextCursor::End);
		qApp->processEvents();
	}
	else
	{
		// ============================================================================
		// 恢复正常样式
		// ============================================================================
		ui.pushButton_EmergencyStop->setStyleSheet(
			"QPushButton { background-color: rgb(240, 240, 240); color: red; }"
			"QPushButton:hover { background-color: rgb(200, 197, 196); }");

		ui.textBrowser_IdentifyInfo->append(QStringLiteral("急停已解除"));
		ui.textBrowser_IdentifyInfo->moveCursor(QTextCursor::End);
	}
}



void QtDialog::AutoPinkingStart()
{
	QPushButton* button = qobject_cast<QPushButton*>(sender());

	if (detector == nullptr)
	{
		QMessageBox::critical(this, QStringLiteral("温馨提示"),
			QStringLiteral("未初始化检测-分割模型..."), QMessageBox::Cancel);
		return;
	}

	if (button == ui.pushButton_Start)
	{
		if (AutoPickingAGVRun_once)
		{
			m_picking_step_count = 0;
			m_current_picking_index = 0;
			m_current_step = 0;
			m_stored_trajectory.clear();
			m_stored_result = DetectionResult();

			ui.pushButton_StopForTest->setEnabled(false);
			ui.pushButton_StopForTest->setText("0");
		}

		if (isPickingRunning)
		{
			QMessageBox::information(this, QStringLiteral("提示"),
				QStringLiteral("系统正在运行中..."));
			return;
		}

		ui.pushButton_Start->setText(QStringLiteral("运行中..."));
		ui.pushButton_Start->setEnabled(false);
		qApp->processEvents();

		isPickingRunning = true;

		if (enable_agv)
		{
			cout << "========== 启动AGV持续前进 ==========" << endl;
			emit agv_signals("CarStart");
			emit agv_signals("CarForward");
		}

		QTimer::singleShot(500, this, [this]() {
			emit GetSignal(0);  // 启动左右采摘选择
		});

	}
	else if (button == ui.pushButton_Finish)
	{
		// 停止系统
		isPickingRunning = false;

		// 停止AGV
		if (enable_agv)
		{
			emit agv_signals("CarStop");
		}

		// 停止检测
		if (detection_worker)
		{
			detection_worker->stopDetection();
		}

		ui.pushButton_Start->setText(QStringLiteral("开始"));
		ui.pushButton_Start->setEnabled(true);
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("系统已停止"));
	}
}




void QtDialog::To_right_or_left(qint8 command)
{
	if (command != qint8(0)) return;

	// 右侧采摘
	if (Right_or_Left == 0)
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("进入右侧采摘"));

		// 关闭左相机
		if (Left_camera)
		{
			left_camera_thread->stop_running();
			left_camera_thread->quit();
			left_camera_thread->wait();
			Left_camera = false;
		}

		memcpy(g_eye_to_hand_relation_, g_right_eye_to_hand_relation_,
			sizeof(g_right_eye_to_hand_relation_));

		for (int i = 0; i < 4; i++) {
			// 使用字段宽度 10 并靠右对齐，可以让每一列数字整齐排列
			QString row = QString("  [%1, %2, %3, %4]")
				.arg(g_eye_to_hand_relation_[i][0], 10, 'f', 6)
				.arg(g_eye_to_hand_relation_[i][1], 10, 'f', 6)
				.arg(g_eye_to_hand_relation_[i][2], 10, 'f', 6)
				.arg(g_eye_to_hand_relation_[i][3], 10, 'f', 6);
			ui.textBrowser_IdentifyInfo->append(row);
		}

		// 启动右相机
		if (!Right_camera)
		{
			if (enable_agv)
			{
				emit agv_signals("CarStop");
			}
			AuboRobotTurnMoveTarget(g_rshd);
			right_camera_thread->start();
			Right_camera = true;

			ui.textBrowser_IdentifyInfo->append(QStringLiteral("等待右相机准备..."));
			int wait_count = 0;
			while (wait_count < 30)
			{
				{
					std::lock_guard<std::mutex> lock(right_camera_frame_data.data_mutex);
					if (!right_camera_frame_data.color_image.empty() &&
						!right_camera_frame_data.depth_image.empty() &&
						right_camera_frame_data.intrinColor.width > 0)
					{
						break;
					}
				}
				Sleep(100);
				wait_count++;
				qApp->processEvents();
			}

			if (wait_count >= 30)
			{
				ui.textBrowser_IdentifyInfo->append(QStringLiteral("相机准备超时"));
				return;
			}

			ui.textBrowser_IdentifyInfo->append(QStringLiteral("✓ 右相机已准备好"));
		}

		// 创建并启动检测工作对象
		if (detection_worker)
		{
			detection_worker->stopDetection();
			detection_worker->deleteLater();
			detection_worker = nullptr;
		}

		detection_worker = new DetectionWorker(detector);
		detection_worker->moveToThread(detection_thread);
		detection_worker->setCamera(0);
		detection_worker->setEyeToHandMatrix(g_right_eye_to_hand_relation_);
		detection_worker->setOnceMode(AutoPickingAGVRun_once);
		detection_worker->setPathChecker(path_checker);

		// 连接信号
		connect(detection_worker, &DetectionWorker::detectionResult,
			this, &QtDialog::onDetectionResult, Qt::QueuedConnection);
		connect(detection_worker, &DetectionWorker::needStopCar,
			this, &QtDialog::onNeedStopCar, Qt::QueuedConnection);
		connect(detection_worker, &DetectionWorker::needMoveCar,
			this, &QtDialog::onNeedMoveCar, Qt::QueuedConnection);
		connect(detection_worker, &DetectionWorker::needPicking,
			this, &QtDialog::onNeedPicking, Qt::QueuedConnection);

		if (!detection_thread->isRunning())
		{
			detection_thread->start();
		}

		// 启动AGV持续前进
		if (enable_agv)
		{
			emit agv_signals("CarForward");
		}

		// 启动检测
		QMetaObject::invokeMethod(detection_worker, "startDetection",
			Qt::QueuedConnection);
	}
	// 左侧采摘（完全相同的逻辑）
	else if (Right_or_Left == 1)
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("进入左侧采摘"));

		if (Right_camera)
		{
			right_camera_thread->stop_running();
			right_camera_thread->quit();
			right_camera_thread->wait();
			Right_camera = false;
		}

		memcpy(g_eye_to_hand_relation_, g_left_eye_to_hand_relation_,
			sizeof(g_left_eye_to_hand_relation_));

		for (int i = 0; i < 4; i++) {
			// 使用字段宽度 10 并靠右对齐，可以让每一列数字整齐排列
			QString row = QString("  [%1, %2, %3, %4]")
				.arg(g_eye_to_hand_relation_[i][0], 10, 'f', 6)
				.arg(g_eye_to_hand_relation_[i][1], 10, 'f', 6)
				.arg(g_eye_to_hand_relation_[i][2], 10, 'f', 6)
				.arg(g_eye_to_hand_relation_[i][3], 10, 'f', 6);
			ui.textBrowser_IdentifyInfo->append(row);
		}

		if (!Left_camera)
		{
			if (enable_agv)
			{
				emit agv_signals("CarStop");
			}
			AuboRobotTurnMoveTarget(g_rshd);
			left_camera_thread->start();
			Left_camera = true;

			ui.textBrowser_IdentifyInfo->append(QStringLiteral("等待左相机准备..."));
			int wait_count = 0;
			while (wait_count < 30)
			{
				{
					std::lock_guard<std::mutex> lock(left_camera_frame_data.data_mutex);
					if (!left_camera_frame_data.color_image.empty() &&
						!left_camera_frame_data.depth_image.empty() &&
						left_camera_frame_data.intrinColor.width > 0)
					{
						break;
					}
				}
				Sleep(100);
				wait_count++;
				qApp->processEvents();
			}

			if (wait_count >= 30)
			{
				ui.textBrowser_IdentifyInfo->append(QStringLiteral("相机准备超时"));
				return;
			}

			ui.textBrowser_IdentifyInfo->append(QStringLiteral("✓ 左相机已准备好"));
		}

		if (detection_worker)
		{
			detection_worker->stopDetection();
			detection_worker->deleteLater();
			detection_worker = nullptr;
		}

		detection_worker = new DetectionWorker(detector);
		detection_worker->moveToThread(detection_thread);
		detection_worker->setCamera(1);
		detection_worker->setEyeToHandMatrix(g_left_eye_to_hand_relation_);
		detection_worker->setOnceMode(AutoPickingAGVRun_once);
		detection_worker->setPathChecker(path_checker);

		connect(detection_worker, &DetectionWorker::detectionResult,
			this, &QtDialog::onDetectionResult, Qt::QueuedConnection);
		connect(detection_worker, &DetectionWorker::needStopCar,
			this, &QtDialog::onNeedStopCar, Qt::QueuedConnection);
		connect(detection_worker, &DetectionWorker::needMoveCar,
			this, &QtDialog::onNeedMoveCar, Qt::QueuedConnection);
		connect(detection_worker, &DetectionWorker::needPicking,
			this, &QtDialog::onNeedPicking, Qt::QueuedConnection);

		if (!detection_thread->isRunning())
		{
			detection_thread->start();
		}

		if (enable_agv)
		{
			emit agv_signals("CarForward");
		}

		QMetaObject::invokeMethod(detection_worker, "startDetection",
			Qt::QueuedConnection);
	}
}




void QtDialog::PinkTarget(qint8 command)
{
	if (command != qint8(3)) return;

	ui.pushButton_7->setStyleSheet("QPushButton{background-color:rgb(0,255,0)}");
	qApp->processEvents();

	int pickable_num = current_result.pickable_num;
	vector<vector<double>> target_pos;

	for (int i = 0; i < current_result.stem_num; i++)
	{
		if (current_result.stem_state[i] == 4)
		{
			vector<double> every_pos;
			every_pos.push_back(current_result.robot_pick_points[i].x);
			every_pos.push_back(current_result.robot_pick_points[i].y);
			every_pos.push_back(current_result.robot_pick_points[i].z);
			every_pos.push_back(current_result.robot_stem_direction[i]);
			every_pos.push_back(current_result.end_tool_rotate_angle[i]);
			every_pos.push_back(current_result.end_tool_rotate_angle_1[i]);
			every_pos.push_back(current_result.stem_direction[i]);
			target_pos.push_back(every_pos);
		}
	}

	// 遍历目标并执行采摘
	for (size_t index = 0; index < target_pos.size(); index++)
	{
		qApp->processEvents();
		if (!isPickingRunning) 
		{
			ui.textBrowser_IdentifyInfo->append(QStringLiteral("检测到停止指令，取消剩余采摘目标"));
			break;
		}


		Pos target;
		target.x = target_pos[index].at(0);
		target.y = target_pos[index].at(1);
		target.z = target_pos[index].at(2);
		int robot_direction = (int)target_pos[index].at(3);
		double end_tool_rotate_angle = target_pos[index].at(4);
		double end_tool_rotate_angle_1 = target_pos[index].at(5);
		int image_direction = (int)target_pos[index].at(6);

		if (RobotPicking_T_or_F)
		{
			std::cout << "第" << index << "个目标采摘开始" << std::endl;
			ui.textBrowser_IdentifyInfo->append(
				QStringLiteral("开始采摘第") + QString::number(index + 1) + QStringLiteral("个目标"));

			//bool pick_result = PickTargetStem(g_rshd, target, robot_direction,
			//	end_tool_rotate_angle, end_tool_rotate_angle_1);
			bool pick_result = PickTargetStem(
				g_rshd,
				target,
				robot_direction,
				image_direction,
				end_tool_rotate_angle,
				end_tool_rotate_angle_1,
				path_checker,       // ⭐ 传入路径检查器
				enable_path_check   // ⭐ 传入检查开关
			);
			qApp->processEvents();
		}
	}

	ui.pushButton_7->setStyleSheet("QPushButton{background-color:rgb(225,225,225)}");

	//// 采摘完成后继续前进并重新开始检测
	//ui.textBrowser_IdentifyInfo->append(QStringLiteral("采摘完成，继续前进"));

	//// 通知检测线程继续
	//if (detection_worker)
	//{
	//	QMetaObject::invokeMethod(detection_worker, "continuePicking",
	//		Qt::QueuedConnection);
	//}

	//QTimer::singleShot(200, this, [this]() {
	//	std::cout << "重启AGV前进..." << std::endl;
	//	ui.textBrowser_IdentifyInfo->append(QStringLiteral("重启AGV前进"));
	//	if (enable_agv)
	//	{
	//		emit agv_signals("CarForward");
	//	}
	//});

	if (isPickingRunning)
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("采摘完成，继续前进"));
		// 第一步：200ms后启动小车
		QTimer::singleShot(200, this, [this]() 
		{
			if (isPickingRunning && enable_agv) 
			{
				emit agv_signals("CarForward");
			}
		});
		// 第二步：延迟后再恢复检测
		if (detection_worker)
		{
			int total_delay = 200 + m_resume_detection_delay; 
			QTimer::singleShot(total_delay, this, [this]() 
			{
				if (isPickingRunning) 
				{
					QMetaObject::invokeMethod(detection_worker, "continuePicking", Qt::QueuedConnection);
				}
			});
		}

	}
	else
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("系统已拦截后续动作，AGV 保持停止"));
		emit agv_signals("CarStop");
	}
}


void QtDialog::onDetectionResult(DetectionResult result)
{
	// 保存当前结果
	current_result = result;

	// 更新显示
	display_thread->updateDetectionResult(result);
}

void QtDialog::onNeedStopCar()
{
	if (enable_agv)
	{
		emit agv_signals("CarStop");
	}
	ui.textBrowser_IdentifyInfo->append(QStringLiteral("检测到目标，停车确认"));
}

void QtDialog::onNeedMoveCar()
{
	if (enable_agv)
	{
		emit agv_signals("CarForward");
	}
}

//void QtDialog::onNeedPicking(DetectionResult result)
//{
//	// 保存最终检测结果
//	current_result = result;
//
//	// 停车
//	if (enable_agv)
//	{
//		emit agv_signals("CarStop");
//	}
//
//	ui.textBrowser_IdentifyInfo->append(QStringLiteral("确认目标，开始采摘"));
//
//	// 触发采摘
//	emit GetSignal(3);
//}

void QtDialog::onNeedPicking(DetectionResult result)
{
	// 保存最终检测结果
	current_result = result;

	// 停车
	if (enable_agv)
	{
		emit agv_signals("CarStop");
	}

	ui.textBrowser_IdentifyInfo->append(QStringLiteral("确认目标，准备采摘"));

	// ========================================================================
	// 根据模式选择采摘方式
	// ========================================================================
	if (AutoPickingAGVRun_once)
	{
		if (detection_worker)
		{
			detection_worker->stopDetection();
		}
		// 单次模式：准备逐步采摘
		ui.textBrowser_IdentifyInfo->append(
			QStringLiteral("单次模式：检测到 ") +
			QString::number(result.pickable_num) +
			QStringLiteral(" 个目标，进入逐步采摘模式"));

		// 存储结果
		m_stored_result = result;
		m_picking_step_count = result.pickable_num * 2;  // 2*n
		m_current_picking_index = 0;
		m_current_step = 0;

		// 更新按钮
		ui.pushButton_StopForTest->setEnabled(true);
		ui.pushButton_StopForTest->setStyleSheet("QPushButton{background-color:rgb(100,200,255)}");
		ui.pushButton_StopForTest->setText(QString::number(m_picking_step_count));

		//自动执行第一个目标去程
		QTimer::singleShot(300, this, [this]() 
		{
			ui.textBrowser_IdentifyInfo->append(QStringLiteral(">>> 自动触发第一个目标去程"));
			this->ExecuteStepByStep();
		});

	}
	else
	{
		// 正常模式：自动批量采摘
		emit GetSignal(3);  // 触发原有的采摘逻辑
	}
}


void QtDialog::ChangeAGVForwardDirection()
{
	if (!agv.is_serial_open())
	{
		QMessageBox::warning(this, "警告", "AGV串口未打开，无法切换方向！");
		return;
	}

	// 先停止AGV
	emit agv_signals("CarStop");
	QThread::msleep(200);  // 等待停止命令执行

	// 反转速度方向
	agv.run_speed = -agv.run_speed;
	cout << "agv.run_speed" << agv.run_speed << endl;

}



void QtDialog::ChangeAGVMovement()
{
	// 1. 检查是否正在自动采摘（禁止手动控制）
	if (isPickingRunning)
	{
		QMessageBox::warning(this, "警告", "自动采摘正在运行中，无法手动控制AGV！");

		return;
	}

	// 2. 如果串口未打开，先打开
	if (!agv.is_serial_open())
	{
		cout << "AGV串口未打开,现在正在打开" << endl;

		emit agv_signals("CarStart");  // ⭐ 发送开启串口信号
		QThread::msleep(500);  // 等待串口开启

		// 再次检查
		if (!agv.is_serial_open())
		{
			QMessageBox::warning(this, "错误", "AGV串口开启失败！");
			cout << "AGV串口打开失败" << endl;
			return;
		}
	}

	// 3. 切换运动状态
	if (!isAGVRunning)
	{
		// 当前静止 -> 开始运动
		emit agv_signals("CarForward");
		isAGVRunning = true;

		ui.pushButton_AGVStop->setStyleSheet("QPushButton{background-color:rgb(0,255,0)}");
		ui.pushButton_AGVStop->setText("停止运动");

		cout << "AGV手动启动运动，速度: " << agv.run_speed << " mm/s" << endl;
	}
	else
	{
		// 当前运动 -> 停止
		emit agv_signals("CarStop");
		isAGVRunning = false;

		ui.pushButton_AGVStop->setStyleSheet("");
		ui.pushButton_AGVStop->setText("开始运动");

		cout << "AGV手动停止运动" << endl;
	}
}


void QtDialog::SwitchPickingAGVRun()
{
	// 切换状态
	enable_agv = !enable_agv;

	if (enable_agv)
	{
		// 启用AGV移动
		ui.pushButton_PickingAGVRun->setStyleSheet("QPushButton{background-color:rgb(0,255,0)}");
		ui.pushButton_PickingAGVRun->setText("允许采摘时移动");
		cout << "检测时AGV移动已启用" << endl;
	}
	else
	{
		// 禁用AGV移动
		ui.pushButton_PickingAGVRun->setStyleSheet(""); 
		ui.pushButton_PickingAGVRun->setText("禁止采摘时移动");
		cout << "检测时AGV移动已禁用" << endl;
	}
}


void QtDialog::SwitchAutoPickingOnce()
{
	if (isPickingRunning)
	{
		QMessageBox::warning(this, QStringLiteral("警告"),
			QStringLiteral("请先停止自动采摘再切换模式"));
		return;
	}

	// 切换状态
	AutoPickingAGVRun_once = !AutoPickingAGVRun_once;

	if (AutoPickingAGVRun_once)
	{
		// 启用单次采摘模式
		ui.pushButton_AutoPickingAGVRun_once->setStyleSheet(
			"QPushButton{background-color:rgb(0,255,0)}");
		cout << "单次采摘模式已启用" << endl;

		// 禁用逐步执行按钮（初始状态）
		ui.pushButton_StopForTest->setEnabled(false);
		ui.pushButton_StopForTest->setText("0");
	}
	else
	{
		// 禁用单次采摘模式
		ui.pushButton_AutoPickingAGVRun_once->setStyleSheet("");
		cout << "单次采摘模式已禁用" << endl;

		// 重置状态
		m_picking_step_count = 0;
		m_current_picking_index = 0;
		m_current_step = 0;
		m_stored_result = DetectionResult();
		m_stored_trajectory.clear();

		ui.pushButton_StopForTest->setEnabled(false);
		ui.pushButton_StopForTest->setText("0");
	}
}


void QtDialog::ExecuteStepByStep()
{
	if (m_picking_step_count <= 0 || m_stored_result.pickable_num == 0)
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("没有可执行的采摘步骤"));
		return;
	}

	// 检查索引是否越界
	if (m_current_picking_index >= m_stored_result.pickable_num)
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("所有目标已执行完毕"));

		// 重置状态
		m_picking_step_count = 0;
		m_current_picking_index = 0;
		m_current_step = 0;
		ui.pushButton_StopForTest->setStyleSheet("");
		ui.pushButton_StopForTest->setEnabled(false);
		ui.pushButton_StopForTest->setText("0");
		return;
	}

	// 找到第 m_current_picking_index 个可采摘目标的实际索引
	int actual_index = -1;
	int pickable_count = 0;
	for (int i = 0; i < m_stored_result.stem_num; i++)
	{
		if (m_stored_result.stem_state[i] == 4)
		{
			if (pickable_count == m_current_picking_index)
			{
				actual_index = i;
				break;
			}
			pickable_count++;
		}
	}

	if (actual_index == -1)
	{
		ui.textBrowser_IdentifyInfo->append(QStringLiteral("目标索引错误"));
		return;
	}

	// 如果是目标的去程，先进行路径规划和检查
	if (m_current_step == 0)
	{
		ui.textBrowser_IdentifyInfo->append(
			QStringLiteral("准备执行第") + QString::number(m_current_picking_index + 1) +
			QStringLiteral("/") + QString::number(m_stored_result.pickable_num) +
			QStringLiteral("个目标的去程"));



		////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
		QString info;
		info += "\n╔══════════════════════════════════════════════════════════════╗\n";
		info += "║              单次采摘模式 - 目标详细信息                    ║\n";
		info += "╚══════════════════════════════════════════════════════════════╝\n";
		info += QString("\n目标序号: %1 / %2\n")
			.arg(m_current_picking_index + 1)
			.arg(m_stored_result.pickable_num);
		info += "──────────────────────────────────────────────────────────────\n";

		// RGB图像stem方向
		if (actual_index < m_stored_result.stem_direction.size())
		{
			int stem_dir = m_stored_result.stem_direction[actual_index];
			QString dir_str = (stem_dir == 0) ? "垂直" : (stem_dir == -1 ? "向左" : (stem_dir == 1 ? "向右" : "未知"));
			info += QString("RGB图像stem_direction: %1 (%2)\n").arg(stem_dir).arg(dir_str);
		}

		// 机械臂坐标系stem方向
		if (actual_index < m_stored_result.robot_stem_direction.size())
		{
			int robot_dir = m_stored_result.robot_stem_direction[actual_index];
			QString robot_dir_str;
			switch (robot_dir) {
			case -1: robot_dir_str = "向左"; break;
			case 0:  robot_dir_str = "垂直/中间"; break;
			case 1:  robot_dir_str = "向右"; break;
			case 2:  robot_dir_str = "垂直生长"; break;
			default: robot_dir_str = "无效/未知"; break;
			}
			info += QString("机械臂坐标系robot_stem_direction: %1 (%2)\n").arg(robot_dir).arg(robot_dir_str);
		}

		// Roll角度
		if (actual_index < m_stored_result.end_tool_rotate_angle.size())
		{
			info += QString("末端执行器旋转角度[Roll]: %1°\n")
				.arg(m_stored_result.end_tool_rotate_angle[actual_index], 0, 'f', 2);
		}

		// Yaw角度-机械臂系
		if (actual_index < m_stored_result.end_tool_rotate_angle_1.size())
		{
			info += QString("末端执行器旋转角度[Yaw-机械臂系]: %1°\n")
				.arg(m_stored_result.end_tool_rotate_angle_1[actual_index], 0, 'f', 2);
		}

		// Yaw角度-相机系
		if (actual_index < m_stored_result.end_tool_rotate_angle_1_camera.size())
		{
			info += QString("末端执行器旋转角度[Yaw-相机系]: %1°\n")
				.arg(m_stored_result.end_tool_rotate_angle_1_camera[actual_index], 0, 'f', 2);
		}

		// Yaw角度-深度模型
		if (actual_index < m_stored_result.end_tool_rotate_angle_1_camera_depth_model.size())
		{
			info += QString("末端执行器旋转角度[Yaw-深度模型]: %1°\n")
				.arg(m_stored_result.end_tool_rotate_angle_1_camera_depth_model[actual_index], 0, 'f', 2);
		}

		// 角度来源
		if (actual_index < m_stored_result.angle_source.size())
		{
			int source = m_stored_result.angle_source[actual_index];
			QString source_str = (source == 0) ? "原始深度图" : (source == 1 ? "深度估计模型" : "无效");
			info += QString("角度来源: %1 (%2)\n").arg(source).arg(source_str);
		}

		// 采摘点真实深度
		if (actual_index < m_stored_result.pick_point_depth_real.size())
		{
			uint16_t depth_real = m_stored_result.pick_point_depth_real[actual_index];
			float depth_mm = depth_real / 4.0f;
			info += QString("采摘点真实深度: %1 (4*mm) = %2 mm\n").arg(depth_real).arg(depth_mm, 0, 'f', 2);
		}

		// 机械臂坐标系采摘点位置
		if (actual_index < m_stored_result.robot_pick_points.size())
		{
			cv::Point3f robot_pos = m_stored_result.robot_pick_points[actual_index];
			info += "机械臂坐标系采摘点位置(m):\n";
			info += QString("  X: %1 m\n").arg(robot_pos.x, 0, 'f', 4);
			info += QString("  Y: %1 m\n").arg(robot_pos.y, 0, 'f', 4);
			info += QString("  Z: %1 m\n").arg(robot_pos.z, 0, 'f', 4);
		}

		info += "══════════════════════════════════════════════════════════════\n";

		// 输出到UI（线程安全）
		ui.textBrowser_IdentifyInfo->append(info);

		//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////




		// ====================================================================
		// 打印详细采摘信息
		// ====================================================================
		std::cout << "\n╔══════════════════════════════════════════════════════════════════════════════╗" << std::endl;
		std::cout << "║              单次采摘模式 - 目标详细信息                                      ║" << std::endl;
		std::cout << "╚══════════════════════════════════════════════════════════════════════════════╝" << std::endl;
		std::cout << "\n┌──────────────────────────────────────────────────────────────────────────────┐" << std::endl;
		std::cout << "│ 目标序号: " << (m_current_picking_index + 1) << " / " << m_stored_result.pickable_num << std::endl;
		std::cout << "├──────────────────────────────────────────────────────────────────────────────┤" << std::endl;

		// 1. RGB图像stem方向 (2D)
		if (actual_index < m_stored_result.stem_direction.size())
		{
			int stem_dir = m_stored_result.stem_direction[actual_index];
			std::string dir_str = (stem_dir == 0) ? "垂直" : (stem_dir == -1 ? "向左" : (stem_dir == 1 ? "向右" : "未知"));
			std::cout << "│  RGB图像stem_direction: " << stem_dir << " (" << dir_str << ")" << std::endl;
		}

		// 2. 机械臂坐标系stem方向 (3D)
		if (actual_index < m_stored_result.robot_stem_direction.size())
		{
			int robot_dir = m_stored_result.robot_stem_direction[actual_index];
			std::string robot_dir_str;
			switch (robot_dir) {
			case -1: robot_dir_str = "向左"; break;
			case 0:  robot_dir_str = "垂直/中间"; break;
			case 1:  robot_dir_str = "向右"; break;
			case 2:  robot_dir_str = "垂直生长"; break;
			default: robot_dir_str = "无效/未知"; break;
			}
			std::cout << "│  机械臂坐标系robot_stem_direction: " << robot_dir << " (" << robot_dir_str << ")" << std::endl;
		}

		// 3. 末端执行器旋转角度 Roll
		if (actual_index < m_stored_result.end_tool_rotate_angle.size())
		{
			double roll = m_stored_result.end_tool_rotate_angle[actual_index];
			std::cout << "│  末端执行器旋转角度[Roll]: " << roll << "°" << std::endl;
		}

		// 4. 末端执行器旋转角度 Yaw (机械臂坐标系)
		if (actual_index < m_stored_result.end_tool_rotate_angle_1.size())
		{
			double yaw_robot = m_stored_result.end_tool_rotate_angle_1[actual_index];
			std::cout << "│  末端执行器旋转角度[Yaw-机械臂系]: " << yaw_robot << "°" << std::endl;
		}

		// 5. 末端执行器旋转角度 Yaw (相机坐标系)
		if (actual_index < m_stored_result.end_tool_rotate_angle_1_camera.size())
		{
			double yaw_camera = m_stored_result.end_tool_rotate_angle_1_camera[actual_index];
			std::cout << "│  末端执行器旋转角度[Yaw-相机系]: " << yaw_camera << "°" << std::endl;
		}

		// 6. 末端执行器旋转角度 Yaw (相机坐标系-深度模型)
		if (actual_index < m_stored_result.end_tool_rotate_angle_1_camera_depth_model.size())
		{
			double yaw_model = m_stored_result.end_tool_rotate_angle_1_camera_depth_model[actual_index];
			std::cout << "│  末端执行器旋转角度[Yaw-深度模型]: " << yaw_model << "°" << std::endl;
		}

		// 7. 角度来源
		if (actual_index < m_stored_result.angle_source.size())
		{
			int source = m_stored_result.angle_source[actual_index];
			std::string source_str = (source == 0) ? "原始深度图" : (source == 1 ? "深度估计模型" : "无效");
			std::cout << "│  角度来源: " << source << " (" << source_str << ")" << std::endl;
		}

		// 8. 采摘点真实深度
		if (actual_index < m_stored_result.pick_point_depth_real.size())
		{
			uint16_t depth_real = m_stored_result.pick_point_depth_real[actual_index];
			float depth_mm = depth_real / 4.0f;  // 转换为mm
			std::cout << "│  采摘点真实深度: " << depth_real << " (4*mm) = " << depth_mm << " mm" << std::endl;
		}

		// 9. 机械臂坐标系采摘点位置
		if (actual_index < m_stored_result.robot_pick_points.size())
		{
			cv::Point3f robot_pos = m_stored_result.robot_pick_points[actual_index];
			std::cout << "│  机械臂坐标系采摘点位置(m):" << std::endl;
			std::cout << "│    X: " << robot_pos.x << " m" << std::endl;
			std::cout << "│    Y: " << robot_pos.y << " m" << std::endl;
			std::cout << "│    Z: " << robot_pos.z << " m" << std::endl;
		}

		std::cout << "└──────────────────────────────────────────────────────────────────────────────┘" << std::endl;
		std::cout << "╚══════════════════════════════════════════════════════════════════════════════╝\n" << std::endl;








		// 获取目标信息
		Pos target;
		target.x = m_stored_result.robot_pick_points[actual_index].x;
		target.y = m_stored_result.robot_pick_points[actual_index].y;
		target.z = m_stored_result.robot_pick_points[actual_index].z;

		int robot_direction = m_stored_result.robot_stem_direction[actual_index];
		int image_direction = m_stored_result.stem_direction[actual_index];
		double end_tool_rotate_angle = m_stored_result.end_tool_rotate_angle[actual_index];
		double end_tool_rotate_angle_1 = m_stored_result.end_tool_rotate_angle_1[actual_index];

		double target_pos[3] = { target.x, target.y, target.z };
		Motion_Plan mp;

		// 生成轨迹
		std::vector<std::vector<double>> exe_joint = mp.m_plan(
			target_pos,
			robot_direction,
			image_direction,
			end_tool_rotate_angle,
			end_tool_rotate_angle_1
		);

		if (exe_joint.size() == 0)
		{
			ui.textBrowser_IdentifyInfo->append(
				QStringLiteral("第") + QString::number(m_current_picking_index + 1) +
				QStringLiteral("个目标运动规划失败，跳过（-2步）"));

			// 跳过这个目标
			m_picking_step_count -= 2;
			m_current_picking_index++;
			m_current_step = 0;

			ui.pushButton_StopForTest->setText(QString::number(m_picking_step_count));

			if (m_picking_step_count <= 0)
			{
				ui.pushButton_StopForTest->setStyleSheet("");
				ui.pushButton_StopForTest->setEnabled(false);
			}
			return;
		}

		// 路径安全检查
		if (enable_path_check && path_checker != nullptr)
		{
			bool is_safe = path_checker->checkTrajectory(exe_joint, true);

			if (!is_safe)
			{
				ui.textBrowser_IdentifyInfo->append(
					QStringLiteral("第") + QString::number(m_current_picking_index + 1) +
					QStringLiteral("个目标路径检查不通过，跳过（-2步）"));

				// 跳过这个目标
				m_picking_step_count -= 2;
				m_current_picking_index++;
				m_current_step = 0;

				ui.pushButton_StopForTest->setText(QString::number(m_picking_step_count));

				if (m_picking_step_count <= 0)
				{
					ui.pushButton_StopForTest->setStyleSheet("");
					ui.pushButton_StopForTest->setEnabled(false);
				}
				return;
			}
		}

		ui.textBrowser_IdentifyInfo->append(QStringLiteral("路径检查通过，开始执行去程"));

		// 存储轨迹供回程使用
		m_stored_trajectory = exe_joint;

		// 执行去程（前半部分）
		double move_joint[6];
		int total_waypoints = exe_joint.size();
		int halfway_index = total_waypoints / 2;
		double ahead_dis = 0.020;

		rs_set_arrival_ahead_distance(g_rshd, ahead_dis);

		bool success = true;
		for (int i = 0; i <= halfway_index; i++)
		{
			for (int j = 0; j < 6; j++)
			{
				move_joint[j] = exe_joint[i][j];
			}

			if (RS_SUCC != rs_move_joint(g_rshd, move_joint, true))
			{
				ui.textBrowser_IdentifyInfo->append(QStringLiteral("去程执行失败"));
				success = false;
				break;
			}
		}

		if (success)
		{
			// 到达采摘点
			rs_set_no_arrival_ahead(g_rshd);
			for (int j = 0; j < 6; j++)
			{
				move_joint[j] = exe_joint[halfway_index][j];
			}
			rs_move_joint(g_rshd, move_joint, true);

			// 夹爪闭合
			CutTargetStem(g_rshd, 1);

			ui.textBrowser_IdentifyInfo->append(
				QStringLiteral("第") + QString::number(m_current_picking_index + 1) +
				QStringLiteral("个目标去程完成"));

			// 更新状态：进入回程
			m_current_step = 1;
			m_picking_step_count--;
			ui.pushButton_StopForTest->setText(QString::number(m_picking_step_count));
		}
		else
		{
			// 失败，跳过
			m_picking_step_count -= 2;
			m_current_picking_index++;
			m_current_step = 0;
			ui.pushButton_StopForTest->setText(QString::number(m_picking_step_count));
		}
	}
	else // m_current_step == 1，执行回程
	{
		ui.textBrowser_IdentifyInfo->append(
			QStringLiteral("执行第") + QString::number(m_current_picking_index + 1) +
			QStringLiteral("个目标的回程"));

		if (m_stored_trajectory.empty())
		{
			ui.textBrowser_IdentifyInfo->append(QStringLiteral("轨迹数据丢失"));
			return;
		}

		// 执行回程（后半部分）
		double move_joint[6];
		int total_waypoints = m_stored_trajectory.size();
		int halfway_index = total_waypoints / 2;
		double ahead_dis = 0.008;

		rs_set_arrival_ahead_distance(g_rshd, ahead_dis);

		bool success = true;
		for (int i = halfway_index + 1; i < total_waypoints; i++)
		{
			for (int j = 0; j < 6; j++)
			{
				move_joint[j] = m_stored_trajectory[i][j];
			}

			if (RS_SUCC != rs_move_joint(g_rshd, move_joint, true))
			{
				ui.textBrowser_IdentifyInfo->append(QStringLiteral("回程执行失败"));
				success = false;
				break;
			}
		}

		// 夹爪松开
		CutTargetStem(g_rshd, 2);

		ui.textBrowser_IdentifyInfo->append(
			QStringLiteral("第") + QString::number(m_current_picking_index + 1) +
			QStringLiteral("个目标回程完成"));

		// 更新状态：进入下一个目标
		m_current_step = 0;
		m_current_picking_index++;
		m_picking_step_count--;
		m_stored_trajectory.clear();

		ui.pushButton_StopForTest->setText(QString::number(m_picking_step_count));

		// 检查是否全部完成
		if (m_picking_step_count <= 0)
		{
			ui.textBrowser_IdentifyInfo->append(QStringLiteral("所有采摘步骤已完成"));
			ui.pushButton_StopForTest->setStyleSheet("");
			ui.pushButton_StopForTest->setEnabled(false);
			ui.pushButton_StopForTest->setText("0");

			m_picking_step_count = 0;
			m_current_picking_index = 0;
			m_current_step = 0;
			m_stored_result = DetectionResult();
			m_stored_trajectory.clear();

			// 重置状态
			m_picking_step_count = 0;
			m_current_picking_index = 0;
		}
	}
}