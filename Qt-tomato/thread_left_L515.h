#pragma once
#include "L515.h"
using namespace std;
#include <QThread>

extern Frame_Data left_camera_frame_data;
extern volatile bool thread_left_img;


class thread_left_camera : public QThread
{
    Q_OBJECT
public:
    explicit thread_left_camera(QObject* parent = 0);               //禁止隐式类型转换

    void stop_running();                                            //通知线程停止运行                                        

protected:
    void run() override;                                            //重写 run() [自定义任务模式]

private:
    volatile bool left_isStop;


signals:

};
