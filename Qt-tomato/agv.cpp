#include "agv.h"

string g_car_addr = "192.168.75.128";     //agv的地址，貌似没有用


AGV agv;								  //实例化AGV
union ReturnRobotData ReturnRobotData;
serial_msg_check_t serial_msg_check;



AGV::AGV()
{
	agv_hCom = INVALID_HANDLE_VALUE;
	car_forward_sign = false;
	car_turn_sign = false;
	num_read = 0;
	run_speed_last = 0;
}



AGV::~AGV()
{
	serial_close();
}


bool AGV::serial_open_internal(LPCWSTR COMx, int BaudRate)
{
	agv_hCom = CreateFile(      //Windows API 的核心函数，用于创建/打开文件、设备、管道等资源，并返回操作句柄
		COMx,                   // 串口名称
		GENERIC_READ | GENERIC_WRITE, // 读写权限
		0,                      // 共享模式（0表示不共享）
		NULL,                   // 安全属性
		OPEN_EXISTING,          // 打开已存在的设备
		0,                      // 同步方式
		NULL                    // 模板文件句柄
	);

	if (agv_hCom == INVALID_HANDLE_VALUE)
	{
		wcout << L"串口" << COMx << L"打开失败" << endl;    //cout默认处理的是 ​​窄字符（char）
		return false;
	}

	//设置输入输出缓冲区：
	SetupComm(agv_hCom, RX_BUFFER_SIZE, RX_BUFFER_SIZE);

	//配置串口参数
	DCB dcb1;     // DataControllBlock 数据控制块
	if (!GetCommState(agv_hCom, &dcb1))   // 获取串口的当前配置状态
	{
		cout << "获取串口状态失败" << std::endl;
		CloseHandle(agv_hCom);
		agv_hCom = INVALID_HANDLE_VALUE;
		return false;
	}
	dcb1.BaudRate = BaudRate;   // 波特率 
	dcb1.ByteSize = 8;          // 数据位 8，即每个字节由 8 位数据位 组成
	dcb1.Parity = NOPARITY;     // 无校验位
	dcb1.StopBits = ONESTOPBIT; // 1个停止位
	dcb1.fParity = FALSE;       // 不强制校验
	dcb1.fNull = FALSE;         // 允许 传输 NULL（0x00）字符

	/************************************************************/
	//一帧数据一共22字节，而dcb1.ByteSize = 8，所以一共176位，理论上一秒钟能传输的数据为 BaudRate/176 帧
	/************************************************************/

	if (!SetCommState(agv_hCom, &dcb1))
	{
		cerr << "串口配置参数失败: " << endl;
		CloseHandle(agv_hCom);
		agv_hCom = INVALID_HANDLE_VALUE;
		return false;
	}

	// ✅ 关键修改：设置串口超时参数
	COMMTIMEOUTS timeouts;
	timeouts.ReadIntervalTimeout = 50;         // 两个字节间最大间隔50ms
	timeouts.ReadTotalTimeoutMultiplier = 10;  // 每字节超时10ms
	timeouts.ReadTotalTimeoutConstant = 500;   // 总超时500ms
	timeouts.WriteTotalTimeoutMultiplier = 10;
	timeouts.WriteTotalTimeoutConstant = 500;

	if (!SetCommTimeouts(agv_hCom, &timeouts))
	{
		cerr << "设置串口超时失败" << endl;
		CloseHandle(agv_hCom);
		agv_hCom = INVALID_HANDLE_VALUE;
		return false;
	}

	/*
	PURGE_TXCLEAR​​	​​清空发送缓冲区​​（尚未发送出去的数据会被丢弃）。
	​​PURGE_RXCLEAR​​	​​清空接收缓冲区​​（已接收但未读取的数据会被丢弃）。
	​​PURGE_TXABORT​​	​​立即终止所有未完成的发送操作​​（异步写入会被强制取消）。
	PURGE_RXABORT​​	​​立即终止所有未完成的接收操作​​（异步读取会被强制取消）。
	*/
	//清空串口缓存
	PurgeComm(agv_hCom, PURGE_TXCLEAR | PURGE_RXCLEAR | PURGE_TXABORT | PURGE_RXABORT);

	wcout << L"串口" << COMx << L"打开成功" << endl;
	return true;
}


bool AGV::serial_open(LPCWSTR COMx, int BaudRate)
{
	lock_guard<mutex> lock(serial_mutex);

	// 如果已经打开，直接返回成功
	if (agv_hCom != NULL && agv_hCom != INVALID_HANDLE_VALUE)
	{
		wcout << L"串口" << COMx << L"已经打开" << endl;
		return true;
	}

	return serial_open_internal(COMx, BaudRate);
}


void AGV::serial_close_internal()
{
	if (agv_hCom != NULL && agv_hCom != INVALID_HANDLE_VALUE)
	{
		if (CloseHandle(agv_hCom))
		{
			agv_hCom = INVALID_HANDLE_VALUE;
			cout << "串口成功关闭" << endl;
		}
		else
		{
			cout << "串口关闭失败" << endl;
		}
	}
	else
	{
		cout << "串口早已关闭" << endl;
	}
	car_forward_sign = false;
	car_turn_sign = false;
}


void AGV::serial_close()
{
	lock_guard<mutex> lock(serial_mutex);
	serial_close_internal();
}


bool AGV::is_serial_open() const
{
	lock_guard<mutex> lock(serial_mutex);
	bool result = agv_hCom != NULL && agv_hCom != INVALID_HANDLE_VALUE;
	return result;
}


void AGV::manage_serial_connection(LPCWSTR COMx, int baudRate)
{
	lock_guard<mutex> lock(serial_mutex);

	if (agv_hCom == NULL || agv_hCom == INVALID_HANDLE_VALUE)
	{
		serial_open_internal(COMx, baudRate);
	}
	else
	{
		serial_close_internal();
	}
}


int AGV::serial_read(u8 str[], int size)
{
	lock_guard<mutex> lock(serial_mutex);

	if (agv_hCom == NULL || agv_hCom == INVALID_HANDLE_VALUE)
	{
		cout << "串口未打开，无法读取数据" << endl;
		return 0;
	}

	DWORD bytesRead;   //实际读取到的字节数数量
	bool result = ReadFile(agv_hCom, str, size, &bytesRead, NULL);    //参数解析：第二个是用于接受读取的数据的缓冲区，第三个是希望读取的字节数，第四个是实际读取的字节数

	if (!result)
	{
		cout << "读取串口失败" << endl;
		return 0;
	}

	//清空的是串口硬件驱动内部的接收缓冲区​（即 Windows 系统管理的底层缓冲区），而不是u8 str[]缓冲区
	PurgeComm(agv_hCom, PURGE_RXABORT | PURGE_RXCLEAR);  //清除缓冲区数据（URGE_RXCLEAR - 清除接收缓冲区、PURGE_RXABORT - 终止所有挂起的读取操作）

	return bytesRead;
}


bool AGV::serial_write(const u8 buffer[])
{
	lock_guard<mutex> lock(serial_mutex);

	if (agv_hCom == NULL || agv_hCom == INVALID_HANDLE_VALUE)
	{
		cerr << "串口未打开，无法写入数据" << endl;
		return false;
	}

	COMSTAT ComStat;
	DWORD dwErrorFlags;
	ClearCommError(agv_hCom, &dwErrorFlags, &ComStat);  //用于清除串口通信中的错误标志，并获取当前串口缓冲区状态

	DWORD bytesWritten = 0;
	bool result = WriteFile(agv_hCom, buffer, TX_BUFFER_SIZE, &bytesWritten, NULL);

	if (!result || bytesWritten != TX_BUFFER_SIZE)
	{
		cerr << "串口写入失败，写入字节数: " << bytesWritten << endl;
		return false;
	}
	return true;
}


bool AGV::send_data()
{
	bool result = serial_write(serial_msg_check.tx_buffer);		//serial_write已经包含了锁，这里不需要再加锁

	if (!result)
	{
		return false;
	}
	else
	{
		cout << "AGV::send_data,sucess" << endl;
		return true;
	}
}


void AGV::agv_control(int stop, int run_speed, int turn_speed, int magnetic_sensor_state)
{
	int temp_check = 0;
	u8 run_speed_l, run_speed_h, turn_speed_l, turn_speed_h,
		ultra_sound_distance_l, ultra_sound_distance_h, check_h = 0, check_l = 0;	//分别是直线速度、转向速度、超声波距离、校验码低八位与高八位

	//把数据拆成高8位和低8位，是为了符合串口通信按字节传输的规则[一次只能传送一个字节]
	run_speed_h = (run_speed & 0xff00) >> 8;	//取run_speed 十六位二进制的高八位[0xff00: 1111 1111 0000 0000]
	run_speed_l = run_speed & 0xff;				//取run_speed 的低八位
	turn_speed_h = (turn_speed & 0xff00) >> 8;
	turn_speed_l = turn_speed & 0xff;
	ultra_sound_distance_h = (ultra_sound_distance & 0xff00) >> 8;
	ultra_sound_distance_l = ultra_sound_distance & 0xff;


	memset(serial_msg_check.tx_buffer, 0, sizeof(serial_msg_check.tx_buffer));
	serial_msg_check.tx_buffer[0] = 0xDE;							//帧头1
	serial_msg_check.tx_buffer[1] = 0xED;							//帧头2
	serial_msg_check.tx_buffer[2] = TX_BUFFER_SIZE;					//数据包长度
	serial_msg_check.tx_buffer[3] = 0x02;
	serial_msg_check.tx_buffer[4] = 0x01;
	serial_msg_check.tx_buffer[5] = 0x00;
	serial_msg_check.tx_buffer[6] = stop; 							//stop软件急停，打开后小车紧急停车
	serial_msg_check.tx_buffer[7] = 0x01;							//打开后 AGV 以 50Hz 的频率上传小车状态信息
	serial_msg_check.tx_buffer[8] = run_speed_l;
	serial_msg_check.tx_buffer[9] = run_speed_h;
	serial_msg_check.tx_buffer[10] = turn_speed_l;
	serial_msg_check.tx_buffer[11] = turn_speed_h;
	serial_msg_check.tx_buffer[12] = ultra_sound_distance_l;
	serial_msg_check.tx_buffer[13] = ultra_sound_distance_h;
	serial_msg_check.tx_buffer[14] = 0x00;							//0: 关闭  1: 打开	充电桩内部继电器开关,小车若未搭配回充模块，则设置为 0 即可
	serial_msg_check.tx_buffer[15] = 0x00;							//0: 关闭  1: 打开  充电桩内部继电器开关,小车若未搭配回充模块，则设置为 0 即可
	serial_msg_check.tx_buffer[16] = magnetic_sensor_state;			//磁条传感器的升降

	for (u8 i = 0; i < sizeof(serial_msg_check.tx_buffer) - 2; i++)
	{
		temp_check += serial_msg_check.tx_buffer[i];
	}

	check_h = (temp_check & 0xff00) >> 8;
	check_l = temp_check & 0xff;

	serial_msg_check.tx_buffer[20] = check_l;
	serial_msg_check.tx_buffer[21] = check_h;
}