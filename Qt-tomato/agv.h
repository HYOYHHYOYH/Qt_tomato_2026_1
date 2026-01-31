
#pragma once
#include <string>
#include <iostream>
#include <tchar.h>
#include <Windows.h>
#include <mutex>
using namespace std;

class AGV;

extern string g_car_addr;
extern AGV agv;


typedef unsigned char      u8;    //1字节，0-255整数，可以用十进制、十六进制、八进制、二进制赋值
typedef unsigned short int u16;   //2字节

#define HEADE_BYTE_NUM    (2)     //帧/包头     占 2 字节
#define LEN_BYTE_NUM      (1)     //帧/包长度   占 1 字节
#define CMD_BYTE_NUM      (1)     //命令码      占 1 字节
#define DATA_BYTE_NUM     (16)    //数据        占 16 字节  是小车状态最少需要长度
#define CHECK_BYTE_NUM    (2)     //校验码      占 2 字节

#define RX_BUFFER_SIZE    (HEADE_BYTE_NUM + LEN_BYTE_NUM + CMD_BYTE_NUM + DATA_BYTE_NUM + CHECK_BYTE_NUM)    //串口接收数据缓存大小  22
#define TX_BUFFER_SIZE    (HEADE_BYTE_NUM + LEN_BYTE_NUM + CMD_BYTE_NUM + DATA_BYTE_NUM + CHECK_BYTE_NUM)    //串口发送数据缓存大小  22

#define SERIAL_PACK_HEAD_1    (0xDE)
#define SERIAL_PACK_HEAD_2    (0xED)

struct serial_msg_check_s
{
	u8 tx_buffer[TX_BUFFER_SIZE];    //u8型一维数组
};

//返回数据
union ReturnRobotData
{
	u8 data[22];    //22字节原始数据
	struct
	{
		u8 header1;    //帧头1
		u8 header2;    //帧头2
		u8 len;		   //数据包长度
		u8 cmd;        //命令码
		u16 num;
		u16 vol;	   //电压
		u16 error;	   // 错误状态
		u16 per;	   // 外设状态   
		u16 card;
		u16 csb;
		u16 lwheel;    // 左轮速度
		u16 rwheel;    // 右轮速度
		u16 Checksum;  //校验码
	}prot;
};

typedef struct serial_msg_check_s serial_msg_check_t;
extern union ReturnRobotData ReturnRobotData;
extern serial_msg_check_t serial_msg_check;



class AGV
{
public:
	AGV();
	~AGV();

public:
	void manage_serial_connection(LPCWSTR COMx = _T("COM1"), int baudRate = 115200);		//串口开启与关闭   使用该函数则：开启->关闭   关闭->开启
	bool serial_open(LPCWSTR COMx = _T("COM1"), int BaudRate = 115200);						//串口初始化与打开
	void serial_close();																	//串口关闭
	int serial_read(u8 str[], int size);													//读串口，读取数据到自定义缓冲区， 第一个参数是用于存储读取数据的缓冲区，一般使用指针，第二个参数是缓冲区的大小
	bool serial_write(const u8 buffer[]);													//写串口，第二个参数是自定义缓冲区，函数将自定义缓冲区中的数据复制到系统的串口发送缓冲区，由操作系统驱动逐字节发送到串口硬件
	bool send_data();																		//发送串口数据[即调用serial_write函数]
	void agv_control(int stop, int run_speed, int turn_speed, int magnetic_sensor_state);	//AGV小控制
	bool is_serial_open() const;															//串口状态检查

private:
	bool serial_open_internal(LPCWSTR COMx, int BaudRate);									//串口初始化与打开[不加锁，由公共接口调用时加锁]
	void serial_close_internal();															//串口关闭[不加锁，由公共接口调用时加锁]

public:
	volatile bool car_forward_sign;
	volatile bool car_turn_sign;


	int num_read;																	    //串口读取的实际字节数
	short int run_speed = -75;														    //默认车速 单位：mm/s
	short int run_speed_last;														    //记录速度改变前速度
	short int turn_speed = 10;															//默认转弯速度
	short int ultra_sound_distance = 300;												//超声波距离
	int magnetic_sensor_state = 1;														//磁条传感器状态[1：上升   0：下降]

private:
	mutable mutex serial_mutex;															//串口互斥锁
	HANDLE agv_hCom;																	//串口句柄


};
