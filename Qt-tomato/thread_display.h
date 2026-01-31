#pragma once
#include <QThread>
#include <QLabel>
#include <QScrollArea>
#include <QPixmap>
#include <QImage>
#include <QMutex>
#include <QWaitCondition>
#include <opencv2/opencv.hpp>
#include "YOLOv11.h"
#include "config.h"

class DisplayThread : public QThread
{
    Q_OBJECT
public:
    DisplayThread(QScrollArea* scroll_area, QObject* parent = nullptr);
    ~DisplayThread();

    // 更新检测结果
    void updateDetectionResult(const DetectionResult& result);

    // 停止线程
    void stopThread();

protected:
    void run() override;

private:
    // 绘制检测结果到图像上
    cv::Mat drawDetectionResult(const DetectionResult& result);

private:
    QScrollArea* m_scroll_area;          // 图像显示区域
    QLabel* m_image_label;               // 固定的图像标签，避免重复创建
    DetectionResult m_current_result;    // 当前检测结果
    bool m_has_new_result;               // 是否有新结果
    bool m_running;                      // 线程运行标志
    QMutex m_mutex;                      // 互斥锁
    QWaitCondition m_condition;          // 条件变量

signals:
    void imageUpdated(QPixmap pixmap);           // 图像更新信号

private slots:
    void onImageUpdated(QPixmap pixmap);         // 处理图像更新
};
