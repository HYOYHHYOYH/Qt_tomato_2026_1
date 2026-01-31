#include "agv_worker.h"

AGVWorker::AGVWorker(QObject* parent) : QObject(parent)
{
    m_move_timer = new QTimer(this);
    m_should_move = false;
    m_is_moving = false;

    connect(m_move_timer, &QTimer::timeout, this, &AGVWorker::sendMoveCommand);
}

void AGVWorker::startContinuousMoving()
{
    QMutexLocker locker(&m_state_mutex);

    if (!agv.is_serial_open())
    {
        cout << "AGV串口未打开，无法移动" << endl;
        return;
    }

    if (m_is_moving)
    {
        cout << "AGV已在移动中" << endl;
        return;
    }

    m_should_move = true;
    m_is_moving = true;

    // 立即发送一次命令
    agv.agv_control(0, agv.run_speed, 0, 1);
    agv.send_data();

    // 启动定时器，每100ms发送一次
    //m_move_timer->start(100);
    m_move_timer->start(50);

    cout << "AGV开始持续前进" << endl;
}

void AGVWorker::stopContinuousMoving()
{
    QMutexLocker locker(&m_state_mutex);
    if (!m_should_move && !m_is_moving) return;

    m_should_move = false;
    m_is_moving = false;
    m_move_timer->stop();

    if (agv.is_serial_open())
    {
        ////////////////////////////////////////////////////////////////////////
        int current_speed = agv.run_speed;
        while (abs(current_speed) > 10)  // 降至10mm/s以下
        {
            current_speed = current_speed * 0.6;  // 每次降低40%
            agv.agv_control(0, current_speed, 0, 1);
            agv.send_data();
            QThread::msleep(30);  // 30ms间隔
        }
        ///////////////////////////////////////////////////////////////////////////

        // 发送停止命令（连续发3次确保收到）
        for (int i = 0; i < 3; i++)
        {
            agv.agv_control(1, 0, 0, 1);
            agv.send_data();
            QThread::msleep(50);
        }
    }

    cout << "AGV停止移动" << endl;
}

void AGVWorker::sendMoveCommand()       //定时器绑定的回调函数
{
    if (m_should_move && agv.is_serial_open())
    {
        agv.agv_control(0, agv.run_speed, 0, 1);
        agv.send_data();
    }
}

void AGVWorker::runwork(const string sign)
{
    if (sign == "CarStart")
    {
        cout << "------------------- CarStart --------------" << endl;
        if (agv.is_serial_open())
        {
            cout << "小车串口早已开启" << endl;
        }
        else
        {
            if (agv.serial_open())
            {
                cout << "小车串口打开成功" << endl;
            }
            else
            {
                cout << "小车串口打开失败" << endl;
            }
        }
    }
    else if (sign == "CarForward")
    {
        cout << "【AGVWorker】准备启动持续前进" << endl;
        startContinuousMoving();
    }
    else if (sign == "CarStop")
    {
        cout << "【AGVWorker】准备停止移动" << endl;
        stopContinuousMoving();
    }
    else if (sign == "CarTurnLeft")
    {
        cout << "------------------- CarTurnLeft --------------" << endl;
        agv.agv_control(0, 0, -abs(agv.turn_speed), 1);
        agv.send_data();
    }
    else if (sign == "CarTurnRight")
    {
        cout << "------------------- CarTurnRight --------------" << endl;
        agv.agv_control(0, 0, abs(agv.turn_speed), 1);
        agv.send_data();
    }
    else if (sign == "CarMagicUp")
    {
        cout << "------------------- CarMagicUp --------------" << endl;
        agv.agv_control(1, 0, 0, 1);
        agv.send_data();
    }
    else if (sign == "CarMagicDown")
    {
        cout << "------------------- CarMagicDown --------------" << endl;
        agv.agv_control(1, 0, 0, 0);
        agv.send_data();
    }
}
