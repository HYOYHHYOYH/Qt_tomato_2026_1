#pragma once
#include <QObject>
#include <QMetaType>
#include <QMutex>
#include <atomic>
#include "YOLOv11.h"
#include "L515.h"
#include "auboi5_path_check.h" 
#include "MotionPlan.h"       
#include <QElapsedTimer> 
#include <deque>         

// 注册元类型声明
Q_DECLARE_METATYPE(DetectionResult)

class DetectionWorker : public QObject
{
    Q_OBJECT

public:
    explicit DetectionWorker(YOLOv11* detector, QObject* parent = nullptr);
    ~DetectionWorker();

    void setCamera(int side); // 0:右侧  1:左侧
    void setEyeToHandMatrix(float matrix[4][4]);
    void setPathChecker(Collision_Joint_Checker* checker);

public slots:
    void startDetection();
    void stopDetection();
    void continuePicking(); // 采摘完成，继续检测
    void setOnceMode(bool once_mode);  // 设置单次模式

signals:
    void detectionResult(DetectionResult result);
    void needStopCar();      // 需要停车
    void needMoveCar();      // 需要前进
    void needPicking(DetectionResult result); // 需要采摘

private slots:
    void performDetection(); // 执行单次检测



private:
    YOLOv11* m_detector;
    Collision_Joint_Checker* m_path_checker;
    std::atomic<bool> m_running;
    int m_camera_side; // 0:右  1:左
    float m_eye_to_hand_matrix[4][4];

    bool m_car_stopped;
    int m_detection_frame_count;
    QMutex m_mutex;

    const int num_continuous_detection = 5;                         //停车后连续检测帧数
    std::vector<DetectionResult> m_continuous_results;              //存储连续检测的所有结果

    DetectionResult deal_continuous_result(const std::vector<DetectionResult>& results);                       //处理连续n帧检测结果


    //停车检测有关，即m_continuous_time时间段内连续发生m_continuous_car_stop次停车无目标，则m_agv_run_with_no_detection时间段内移动AGV不停车(依旧检测)
    const qint64 m_continuous_time = 2000;                 // 2000ms 时间窗口
    const int m_continuous_car_stop = 2;                   // 2次停车无目标触发抑制
    const qint64 m_agv_run_with_no_detection = 2000;       // 2000ms 抑制期间不停车

    std::deque<qint64> m_stop_no_target_timestamps;        // 记录"情况A"发生的时间戳（毫秒）
    QElapsedTimer m_global_timer;                          // 全局计时器
    qint64 m_suppress_start_time;                          // 抑制模式开始时间（-1表示未激活）
    bool m_in_suppress_mode;                               // 是否处于抑制模式

    void checkAndUpdateSuppressMode();                     // 检查并更新抑制模式状态
    void clearSuppressState();                             // 清理抑制相关状态

    std::atomic<bool> m_once_mode;                        // 单次模式标志

    bool verifyTargetWithPathCheck(const cv::Mat& rgb_image,        // 二次验证函数[AGV移动过程中在帧A检测到目标不立即停车，而是使用当前帧A RGB与RGBD进行含深度模型检测推理并且进行碰撞检测，依旧含有路径才停车]
        const cv::Mat& depth_image,
        const rs2_intrinsics& intrin,
        DetectionResult& verified_result);
};


