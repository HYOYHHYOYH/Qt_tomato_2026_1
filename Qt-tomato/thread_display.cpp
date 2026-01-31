#include "thread_display.h"
#include <QApplication>
#include <QDebug>


DisplayThread::DisplayThread(QScrollArea* scroll_area, QObject* parent)
    : QThread(parent)
    , m_scroll_area(scroll_area)
    , m_image_label(nullptr)
    , m_has_new_result(false)
    , m_running(true)
{
    // 在主线程中创建QLabel
    m_image_label = new QLabel();
    m_image_label->setAlignment(Qt::AlignCenter);
    m_image_label->setStyleSheet("border: 1px solid gray");

    // 连接信号和槽，使用Qt::QueuedConnection确保线程安全
    connect(this, &DisplayThread::imageUpdated, this, &DisplayThread::onImageUpdated, Qt::QueuedConnection);
}

DisplayThread::~DisplayThread()
{
    stopThread();

    // 清理资源
    if (m_image_label)
    {
        m_image_label->deleteLater();
        m_image_label = nullptr;
    }
}

void DisplayThread::updateDetectionResult(const DetectionResult& result)
{
    QMutexLocker locker(&m_mutex);
    m_current_result = result;
    m_has_new_result = true;
    m_condition.wakeOne();
}

void DisplayThread::stopThread()
{
    {
        QMutexLocker locker(&m_mutex);
        m_running = false;
        m_condition.wakeOne();
    }

    // 等待线程结束
    if (isRunning())
    {
        wait(3000); // 最多等待3秒
        if (isRunning())
        {
            terminate(); // 强制终止
            wait(1000);
        }
    }
}

void DisplayThread::run()
{
    qDebug() << "DisplayThread started";

    while (m_running)
    {
        QMutexLocker locker(&m_mutex);

        // 等待新的检测结果
        while (!m_has_new_result && m_running)
        {
            m_condition.wait(&m_mutex, 100); // 100ms超时，定期检查m_running状态
        }

        if (!m_running)
            break;

        if (m_has_new_result)
        {
            DetectionResult result = m_current_result; // 复制数据
            m_has_new_result = false;
            locker.unlock();

            // 处理检测结果
            if (!result.original_image.empty())
            {
                try
                {
                    // 绘制检测结果
                    cv::Mat processed_image = drawDetectionResult(result);

                    // 转换为Qt图像格式
                    cv::Mat rgb_image;
                    cv::cvtColor(processed_image, rgb_image, cv::COLOR_BGR2RGB);

                    // 调整图像大小以适应显示区域
                    cv::resize(rgb_image, rgb_image, cv::Size(896, 504));

                    QImage q_image(rgb_image.data, rgb_image.cols, rgb_image.rows,
                        rgb_image.step, QImage::Format_RGB888);
                    QPixmap pixmap = QPixmap::fromImage(q_image);

                    // 发射信号更新UI（这会在主线程中执行）
                    emit imageUpdated(pixmap);
                }
                catch (const std::exception& e)
                {
                    qDebug() << "Error in image processing:" << e.what();
                }
            }
        }
    }

    qDebug() << "DisplayThread finished";
}



cv::Mat DisplayThread::drawDetectionResult(const DetectionResult& result)
{
    cv::Mat image = result.original_image.clone();

    // ============================================================================
    // 安全检查：确保所有vector大小一致
    // ============================================================================
    int stem_num = result.stem_num;
    int tomato_num = result.tomato_num;

    // 检查stem数据完整性
    if (stem_num > 0)
    {
        int min_stem_size = std::min({
            (int)result.stem_boxes.size(),
            (int)result.stem_class_ids.size(),
            (int)result.stem_confidences.size()
            });

        if (min_stem_size < stem_num)
        {
            std::cout << "⚠️ 警告：stem数据不完整 - stem_num:" << stem_num
                << " boxes:" << result.stem_boxes.size()
                << " ids:" << result.stem_class_ids.size()
                << " confs:" << result.stem_confidences.size() << std::endl;
            stem_num = min_stem_size;
        }
    }

    // 检查tomato数据完整性
    if (tomato_num > 0)
    {
        int min_tomato_size = std::min({
            (int)result.tomato_boxes.size(),
            (int)result.tomato_class_ids.size(),
            (int)result.tomato_confidences.size()
            });

        if (min_tomato_size < tomato_num)
        {
            std::cout << "⚠️ 警告：tomato数据不完整 - tomato_num:" << tomato_num
                << " boxes:" << result.tomato_boxes.size()
                << " ids:" << result.tomato_class_ids.size()
                << " confs:" << result.tomato_confidences.size() << std::endl;
            tomato_num = min_tomato_size;
        }
    }

    // ============================================================================
    // 绘制stem边界框并打印结果 (当 state 为 3 或 4 时)
    // ============================================================================
    for (int i = 0; i < stem_num; i++)
    {
        // 二次边界检查
        if (i >= result.stem_boxes.size() ||
            i >= result.stem_class_ids.size() ||
            i >= result.stem_confidences.size())
        {
            continue;
        }

        int xmin = static_cast<int>(result.stem_boxes[i].box.x);
        int ymin = static_cast<int>(result.stem_boxes[i].box.y);
        int xmax = static_cast<int>(result.stem_boxes[i].box.z);
        int ymax = static_cast<int>(result.stem_boxes[i].box.w);

        xmin = std::max(0, std::min(xmin, image.cols - 1));
        ymin = std::max(0, std::min(ymin, image.rows - 1));
        xmax = std::max(0, std::min(xmax, image.cols - 1));
        ymax = std::max(0, std::min(ymax, image.rows - 1));

        int class_id = result.stem_class_ids[i];
        if (class_id < 0 || class_id >= class_names.size()) continue;

        float conf = result.stem_confidences[i];
        std::string class_name = class_names[class_id];

        // 获取状态
        bool has_state = (i < result.stem_state.size());
        int current_state = has_state ? result.stem_state[i] : -1;

        // ⭐⭐⭐ 核心逻辑：如果状态等于 3 或 4，打印详细检测结果到控制台信息 ⭐⭐⭐
        //if (current_state == 3 || current_state == 4)
        if (current_state == 4)
        {
            cout<< "" << endl;
            cout << "==================================================================================================" << endl;
            cout << "==================================================================================================" << endl;
            cout << "=============================== 下面是检测为state=4的信息  ==========================================" << endl;

            std::cout << ">>>>>> [STEM " << i << " DETECTED RESULT (State " << current_state << ")] <<<<<<" << std::endl;

            // 1. 2D 状态与方向
            if (i < result.stem_direction.size())
                std::cout << "  2D Direction: " << result.stem_direction[i] << " (-1:L, 0:V, 1:R)" << std::endl;

            // 2. 深度信息 (pick_point_depth_real 单位: 4*mm, 转为 mm)
            if (i < result.pick_point_depth_real.size())
                std::cout << "  Real Depth: " << (result.pick_point_depth_real[i] / 4.0f) << " mm" << std::endl;

            // 3. 机械臂 3D 坐标 (单位: m)
            if (i < result.robot_pick_points.size()) {
                cv::Point3f p = result.robot_pick_points[i];
                std::cout << "  Robot Position (m): X:" << p.x << ", Y:" << p.y << ", Z:" << p.z << std::endl;
            }

            // 4. 末端旋转角度 (Roll / Yaw)
            if (i < result.end_tool_rotate_angle.size())
                std::cout << "  Rotate Angle [Roll]: " << result.end_tool_rotate_angle[i] << " deg" << std::endl;

            if (i < result.end_tool_rotate_angle_1.size())
                std::cout << "  Rotate Angle [Yaw Robot]: " << result.end_tool_rotate_angle_1[i] << " deg" << std::endl;

            if (i < result.end_tool_rotate_angle_1_camera.size())
                std::cout << "  Rotate Angle [Yaw Camera]: " << result.end_tool_rotate_angle_1_camera[i] << " deg" << std::endl;

            // 5. 角度来源与机械臂系方向
            if (i < result.angle_source.size())
                std::cout << "  Angle Source: " << result.angle_source[i] << " (0:Depth, 1:Model, 2:Invalid)" << std::endl;

            if (i < result.robot_stem_direction.size())
                std::cout << "  Robot Stem Direction: " << result.robot_stem_direction[i] << std::endl;

            std::cout << "--------------------------------------------------------" << std::endl;
        }

        // 绘图颜色逻辑
        cv::Scalar color;
        if (current_state == 3 || current_state == 4)
        {
            color = cv::Scalar(
                static_cast<int>(color_cpu[class_id][0] * 255),
                static_cast<int>(color_cpu[class_id][1] * 255),
                static_cast<int>(color_cpu[class_id][2] * 255));
        }
        else
        {
            color = cv::Scalar(0, 0, 255);  // 红色
        }

        cv::rectangle(image, cv::Point(xmin, ymin), cv::Point(xmax, ymax), color, 2);

        std::string label = class_name + ": " + std::to_string(conf).substr(0, 4);
        if (has_state) label += " S:" + std::to_string(result.stem_state[i]);

        if (has_state && result.stem_state[i] != 0 && i < result.stem_direction.size())
        {
            int direction = result.stem_direction[i];
            std::string dir_str = (direction == 0) ? "V" : (direction == -1 ? "L" : (direction == 1 ? "R" : "?"));
            label += " D:" + dir_str;
        }

        int baseline = 0;
        cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
        int label_ymin = std::max(0, ymin - label_size.height - 5);

        cv::rectangle(image, cv::Point(xmin, label_ymin), cv::Point(xmin + label_size.width, ymin), color, -1);
        cv::putText(image, label, cv::Point(xmin, ymin - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
    }

    // ============================================================================
    // 绘制tomato边界框
    // ============================================================================
    for (int i = 0; i < tomato_num; i++)
    {
        if (i >= result.tomato_boxes.size() || i >= result.tomato_class_ids.size() || i >= result.tomato_confidences.size())
            continue;

        int xmin = static_cast<int>(result.tomato_boxes[i].box.x);
        int ymin = static_cast<int>(result.tomato_boxes[i].box.y);
        int xmax = static_cast<int>(result.tomato_boxes[i].box.z);
        int ymax = static_cast<int>(result.tomato_boxes[i].box.w);

        xmin = std::max(0, std::min(xmin, image.cols - 1));
        ymin = std::max(0, std::min(ymin, image.rows - 1));
        xmax = std::max(0, std::min(xmax, image.cols - 1));
        ymax = std::max(0, std::min(ymax, image.rows - 1));

        int class_id = result.tomato_class_ids[i];
        if (class_id < 0 || class_id >= class_names.size()) continue;

        float conf = result.tomato_confidences[i];
        std::string class_name = class_names[class_id];

        cv::Scalar color;
        bool has_state = (i < result.tomato_state.size());
        if (has_state && result.tomato_state[i] == 0) color = cv::Scalar(0, 0, 255);
        else
        {
            color = cv::Scalar(
                static_cast<int>(color_cpu[class_id][0] * 255),
                static_cast<int>(color_cpu[class_id][1] * 255),
                static_cast<int>(color_cpu[class_id][2] * 255));
        }

        cv::rectangle(image, cv::Point(xmin, ymin), cv::Point(xmax, ymax), color, 2);
        std::string label = class_name + ": " + std::to_string(conf).substr(0, 4);
        if (has_state) label += " S:" + std::to_string(result.tomato_state[i]);

        int baseline = 0;
        cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
        int label_ymin = std::max(0, ymin - label_size.height - 5);
        cv::rectangle(image, cv::Point(xmin, label_ymin), cv::Point(xmin + label_size.width, ymin), color, -1);
        cv::putText(image, label, cv::Point(xmin, ymin - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
    }

    const int point_thickness = 2;

    // ============================================================================
    // 绘制stem采摘点
    // ============================================================================
    int valid_pick_points = std::min({ stem_num, (int)result.pick_points.size(), (int)result.stem_state.size() });
    for (int i = 0; i < valid_pick_points; i++)
    {
        Point pick_point = result.pick_points[i];
        int stem_state = result.stem_state[i];

        if ((stem_state == 3 || stem_state == 4) && pick_point.x != -1 && pick_point.y != -1)
        {
            if (pick_point.x >= 0 && pick_point.x < image.cols && pick_point.y >= 0 && pick_point.y < image.rows)
            {
                cv::circle(image, cv::Point(pick_point.x, pick_point.y), 5, cv::Scalar(0, 0, 255), -1);

                float pick_depth_mm = (i < result.pick_point_depth.size()) ? static_cast<float>(result.pick_point_depth[i]) / 4.0f : 0.0f;
                float dilate_depth_mm = (i < result.second_dilate_mask_mean_depth.size()) ? static_cast<float>(result.second_dilate_mask_mean_depth[i]) / 4.0f : 0.0f;

                std::string depth_text = "Pick:" + std::to_string(static_cast<int>(pick_depth_mm)) + "mm Dilate:" + std::to_string(static_cast<int>(dilate_depth_mm)) + "mm";
                cv::putText(image, depth_text, cv::Point(pick_point.x + 10, pick_point.y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 255), 1);
                cv::putText(image, "PICK", cv::Point(pick_point.x + 10, pick_point.y + 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 255), 1);
            }
        }
    }

    // ============================================================================
    // 绘制stem最高点
    // ============================================================================
    int valid_up_points = std::min(stem_num, (int)result.up_points.size());
    for (int i = 0; i < valid_up_points; i++)
    {
        Point highest_point = result.up_points[i];
        if (highest_point.x != -1 && highest_point.y != -1 && highest_point.x >= 0 && highest_point.x < image.cols && highest_point.y >= 0 && highest_point.y < image.rows)
        {
            cv::circle(image, cv::Point(highest_point.x, highest_point.y), 5, cv::Scalar(255, 0, 0), -1);
            cv::putText(image, "HIGH", cv::Point(highest_point.x + 10, highest_point.y - 10), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 0), 1);
        }
    }

    // ============================================================================
    // 绘制stem辅助点
    // ============================================================================
    int valid_aux_points = std::min(stem_num, (int)result.auxiliary_points.size());
    for (int i = 0; i < valid_aux_points; i++)
    {
        Point auxiliary_point = result.auxiliary_points[i];
        if (auxiliary_point.x != -1 && auxiliary_point.y != -1 && auxiliary_point.x >= 0 && auxiliary_point.x < image.cols && auxiliary_point.y >= 0 && auxiliary_point.y < image.rows)
        {
            cv::circle(image, cv::Point(auxiliary_point.x, auxiliary_point.y), 5, cv::Scalar(0, 255, 0), -1);
            cv::putText(image, "AUX", cv::Point(auxiliary_point.x + 10, auxiliary_point.y + 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 0), 1);
        }
    }

    // ============================================================================
    // 绘制stem上下点（用于计算斜率）
    // ============================================================================
    int valid_slope_points = std::min({ stem_num, (int)result.stem_state.size(), (int)result.up_points.size(), (int)result.down_points.size() });
    for (int i = 0; i < valid_slope_points; i++)
    {
        int stem_state = result.stem_state[i];
        Point up_point = result.up_points[i];
        Point down_point = result.down_points[i];

        if (stem_state == 3 || stem_state == 4)
        {
            if (up_point.x != -1 && up_point.y != -1 && up_point.x >= 0 && up_point.x < image.cols && up_point.y >= 0 && up_point.y < image.rows)
            {
                cv::circle(image, cv::Point(up_point.x, up_point.y), 5, cv::Scalar(255, 255, 0), point_thickness);
                cv::putText(image, "UP", cv::Point(up_point.x + 10, up_point.y), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0), 1);
            }
            if (down_point.x != -1 && down_point.y != -1 && down_point.x >= 0 && down_point.x < image.cols && down_point.y >= 0 && down_point.y < image.rows)
            {
                cv::circle(image, cv::Point(down_point.x, down_point.y), 5, cv::Scalar(255, 0, 255), point_thickness);
                cv::putText(image, "DOWN", cv::Point(down_point.x + 10, down_point.y), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 255), 1);
            }
        }
    }

    // ============================================================================
    // 统计信息绘制
    // ============================================================================
    std::string stem_info = "Stems: " + std::to_string(stem_num);
    std::string tomato_info = "Tomatoes: " + std::to_string(tomato_num);
    cv::putText(image, stem_info, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
    cv::putText(image, tomato_info, cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);

    int valid_pick_count = 0;
    int safe_state_size = std::min(stem_num, (int)result.stem_state.size());
    for (int i = 0; i < safe_state_size; i++)
        if (result.stem_state[i] == 3 || result.stem_state[i] == 4) valid_pick_count++;

    std::string pick_info = "Valid Pick Points: " + std::to_string(valid_pick_count);
    std::string pickable_info = "Pickable: " + std::to_string(result.pickable_num);
    cv::putText(image, pick_info, cv::Point(10, 90), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);
    cv::putText(image, pickable_info, cv::Point(10, 120), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 0, 0), 2);

    return image;
}


void DisplayThread::onImageUpdated(QPixmap pixmap)
{
    if (m_scroll_area && m_image_label)
    {
        m_image_label->setPixmap(pixmap);
        m_image_label->resize(pixmap.size());

        // 只在第一次或widget改变时设置
        if (m_scroll_area->widget() != m_image_label)
        {
            m_scroll_area->setWidget(m_image_label);
        }
    }
}
