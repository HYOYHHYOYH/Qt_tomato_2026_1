#include "agv.h"
#include <QObject>
#include <QTimer>
#include <QThread>
#include <QMutex>
using namespace std;


class AGVWorker : public QObject
{
    Q_OBJECT
public:
    explicit AGVWorker(QObject* parent = nullptr);

public slots:
    void runwork(const string sign);
    void startContinuousMoving(); // 持续前进
    void stopContinuousMoving();  // 停止持续前进

private slots:
    void sendMoveCommand(); // 定时发送移动命令

private:
    QTimer* m_move_timer;
    bool m_should_move;
    bool m_is_moving;
    QMutex m_state_mutex;
};