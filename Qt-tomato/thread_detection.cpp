
#include "thread_detection.h"
#include <QTimer>
#include <QThread>
#include <iostream>

extern Frame_Data left_camera_frame_data;
extern Frame_Data right_camera_frame_data;

DetectionWorker::DetectionWorker(YOLOv11* detector, QObject* parent)
    : QObject(parent)
    , m_detector(detector)
    , m_path_checker(nullptr)
    , m_running(false)
    , m_camera_side(1)
    , m_car_stopped(false)
    , m_detection_frame_count(0)
    , m_suppress_start_time(-1)      // 初始化为-1
    , m_in_suppress_mode(false)      // 初始化为false
    , m_once_mode(false)
{
    memset(m_eye_to_hand_matrix, 0, sizeof(m_eye_to_hand_matrix));
    m_global_timer.start();          // 启动全局计时器
}

void DetectionWorker::setPathChecker(Collision_Joint_Checker* checker)
{
    QMutexLocker locker(&m_mutex);
    m_path_checker = checker;
}

bool DetectionWorker::verifyTargetWithPathCheck(const cv::Mat& rgb_image,
    const cv::Mat& depth_image,
    const rs2_intrinsics& intrin,
    DetectionResult& verified_result)
{
    // 1. 使用深度模型进行精确检测
    bool detect_success = m_detector->get_result_with_depth_model(
        const_cast<cv::Mat&>(rgb_image),
        const_cast<cv::Mat&>(depth_image),
        verified_result,
        intrin,
        m_eye_to_hand_matrix,
        m_camera_side,
        true
    );

    if (!detect_success || verified_result.pickable_num == 0)
    {
        return false;
    }


    // 2. 路径验证
    int valid_count = 0;
    Motion_Plan mp;

    for (int i = 0; i < verified_result.stem_num; i++)
    {
        if (i >= verified_result.stem_state.size() || verified_result.stem_state[i] != 4)
            continue;

        // 2.1 获取目标参数
        double target_pos[3] = {
            verified_result.robot_pick_points[i].x,
            verified_result.robot_pick_points[i].y,
            verified_result.robot_pick_points[i].z
        };

        int robot_direction = verified_result.robot_stem_direction[i];
        int image_direction = verified_result.stem_direction[i];
        double rotate_angle = verified_result.end_tool_rotate_angle[i];
        double rotate_angle_1 = verified_result.end_tool_rotate_angle_1[i];

        // 2.2 生成轨迹
        std::vector<std::vector<double>> trajectory = mp.m_plan(
            target_pos,
            robot_direction,
            image_direction,
            rotate_angle,
            rotate_angle_1
        );

        if (trajectory.empty())
        {
            verified_result.stem_state[i] = 3;  // 降级为state=3（有采摘点但不可采）
            continue;
        }


        // 2.3 碰撞检测
        if (m_path_checker != nullptr)
        {
            bool is_safe = m_path_checker->checkTrajectory(trajectory, false);  // 静默检查

            if (!is_safe)
            {
                verified_result.stem_state[i] = 3;
                continue;
            }
        }
        else
        {
            std::cout << "路径检查器未设置，跳过碰撞检测" << std::endl;
        }

        // 2.4 验证通过
        valid_count++;
    }

    // 3. 更新pickable_num
    verified_result.pickable_num = valid_count;
    return valid_count > 0;
}

DetectionWorker::~DetectionWorker()
{
    stopDetection();
}

void DetectionWorker::setCamera(int side)
{
    QMutexLocker locker(&m_mutex);
    m_camera_side = side;
}

void DetectionWorker::setEyeToHandMatrix(float matrix[4][4])
{
    QMutexLocker locker(&m_mutex);
    memcpy(m_eye_to_hand_matrix, matrix, sizeof(m_eye_to_hand_matrix));
}

void DetectionWorker::startDetection()
{
    m_running = true;
    m_car_stopped = false;
    m_detection_frame_count = 0;
    m_continuous_results.clear();

    // 重置抑制相关状态
    clearSuppressState();

    std::cout << "检测线程启动" << std::endl;

    // 使用 QTimer::singleShot 避免阻塞事件循环
    QTimer::singleShot(0, this, &DetectionWorker::performDetection);
}

void DetectionWorker::stopDetection()
{
    m_running = false;
    std::cout << "检测线程停止" << std::endl;
}

void DetectionWorker::continuePicking()
{
    // 采摘完成，重置状态
    m_running = true;
    m_car_stopped = false;
    m_detection_frame_count = 0;
    m_continuous_results.clear();

    // ⭐ 修复：采摘完成后也要清理抑制状态，重新开始计数
    clearSuppressState();

    std::cout << "采摘完成，继续检测（抑制状态已清理）" << std::endl;

    // 继续检测
    if (m_running)
    {
        QTimer::singleShot(0, this, &DetectionWorker::performDetection);
    }
}

// ⭐⭐⭐ 新增函数：清理抑制相关状态 ⭐⭐⭐
void DetectionWorker::clearSuppressState()
{
    m_stop_no_target_timestamps.clear();
    m_suppress_start_time = -1;
    m_in_suppress_mode = false;

    std::cout << "抑制状态已清理，重新开始计数" << std::endl;
}

// ⭐⭐⭐ 检查并更新抑制模式状态 ⭐⭐⭐
void DetectionWorker::checkAndUpdateSuppressMode()
{
    qint64 current_time = m_global_timer.elapsed();

    // 1. 检查是否处于抑制模式，如果是，检查是否过期
    if (m_in_suppress_mode)
    {
        if (current_time - m_suppress_start_time >= m_agv_run_with_no_detection)
        {
            // 抑制期结束
            std::cout << "抑制模式结束（已持续 " << m_agv_run_with_no_detection << "ms），恢复正常检测" << std::endl;
            clearSuppressState();  // 使用统一的清理函数
        }
        else
        {
            // 仍在抑制期内
            qint64 remaining = m_agv_run_with_no_detection - (current_time - m_suppress_start_time);
            std::cout << "抑制模式中，剩余 " << remaining << " ms（即使检测到目标也不停车）" << std::endl;
        }
        return;
    }

    // 2. 移除时间窗口之外的旧记录（只保留时间窗口内的）
    while (!m_stop_no_target_timestamps.empty() &&
        (current_time - m_stop_no_target_timestamps.front()) > m_continuous_time)
    {
        m_stop_no_target_timestamps.pop_front();
    }

    // 3. 检查是否满足触发抑制模式的条件
    if (m_stop_no_target_timestamps.size() >= static_cast<size_t>(m_continuous_car_stop))
    {
        // 触发抑制模式
        m_in_suppress_mode = true;
        m_suppress_start_time = current_time;

        std::cout << "触发抑制模式！" << std::endl;
        std::cout << "    原因：" << m_continuous_time << "ms 内发生 "
            << m_continuous_car_stop << " 次停车无目标（情况A）" << std::endl;
        std::cout << "    抑制时长：" << m_agv_run_with_no_detection << "ms" << std::endl;
        std::cout << "    期间即使检测到目标也不停车，继续前进" << std::endl;
    }
    else if (!m_stop_no_target_timestamps.empty())
    {
        // 显示当前状态（调试用）
        std::cout << "当前状态：" << m_stop_no_target_timestamps.size()
            << "/" << m_continuous_car_stop << " 次情况A（"
            << m_continuous_time << "ms 时间窗口）" << std::endl;
    }
}

void DetectionWorker::performDetection()
{
    if (!m_running)
    {
        return;
    }

    // 1. 获取相机数据
    cv::Mat temp_rgb_image, temp_depth_image;
    rs2_intrinsics temp_intrin;
    bool data_valid = false;

    {
        if (m_camera_side == 0) // 右相机
        {
            std::lock_guard<std::mutex> lock(right_camera_frame_data.data_mutex);
            if (!right_camera_frame_data.color_image.empty() &&
                !right_camera_frame_data.depth_image.empty() &&
                right_camera_frame_data.intrinColor.width > 0)
            {
                temp_rgb_image = right_camera_frame_data.color_image.clone();
                temp_depth_image = right_camera_frame_data.depth_image.clone();
                temp_intrin = right_camera_frame_data.intrinColor;
                data_valid = true;
            }
        }
        else // 左相机
        {
            std::lock_guard<std::mutex> lock(left_camera_frame_data.data_mutex);
            if (!left_camera_frame_data.color_image.empty() &&
                !left_camera_frame_data.depth_image.empty() &&
                left_camera_frame_data.intrinColor.width > 0)
            {
                temp_rgb_image = left_camera_frame_data.color_image.clone();
                temp_depth_image = left_camera_frame_data.depth_image.clone();
                temp_intrin = left_camera_frame_data.intrinColor;
                data_valid = true;
            }
        }
    }

    if (!data_valid)
    {
        QTimer::singleShot(10, this, &DetectionWorker::performDetection);
        return;
    }

    // 2. 执行检测
    DetectionResult result;
    bool is_detection_success = false;

    try {
        if (!m_car_stopped)
        {
            is_detection_success = m_detector->get_result(
                temp_rgb_image, temp_depth_image, result,
                temp_intrin, m_eye_to_hand_matrix, true);
        }
        else
        {
            is_detection_success = m_detector->get_result_with_depth_model(
                temp_rgb_image, temp_depth_image, result,
                temp_intrin, m_eye_to_hand_matrix,
                m_camera_side, true);

            std::cout << "停车检测第 " << m_detection_frame_count << " 帧（深度模型）" << std::endl;
        }
    }
    catch (const std::exception& e) {
        std::cout << "检测异常: " << e.what() << std::endl;
        is_detection_success = false;
    }

    // 检测失败时提前退出，避免状态错乱 
    if (!is_detection_success)
    {
        std::cout << "检测失败，10ms后重试" << std::endl;
        QTimer::singleShot(10, this, &DetectionWorker::performDetection);
        return;
    }


    checkAndUpdateSuppressMode();

    // 发送检测结果用于显示
    emit detectionResult(result);

    // ============================================================================
    // 3. 处理检测逻辑
    // ============================================================================
    if (!m_car_stopped)
    {
        // 前进中检测到目标
        if (result.pickable_num > 0)
        {
            if (m_in_suppress_mode)
            {
                std::cout << "抑制模式中：检测到 " << result.pickable_num
                    << " 个目标，但不停车，继续前进" << std::endl;

                // 继续前进检测（不停车）
                QTimer::singleShot(30, this, &DetectionWorker::performDetection);
            }
            else
            {
                std::cout << "机器人前进中 ---------- 检测到 " << result.pickable_num
                    << " 个潜在目标，开始精确验证" << std::endl;

                DetectionResult verified_result;
                bool verify_passed = verifyTargetWithPathCheck(
                    temp_rgb_image,
                    temp_depth_image,
                    temp_intrin,
                    verified_result
                );

                if (!verify_passed)
                {
                    std::cout << " 精确验证不通过，继续前进\n" << std::endl;
                    QTimer::singleShot(30, this, &DetectionWorker::performDetection);
                }
                else
                {
                    std::cout << " 精确验证通过，停车确认\n" << std::endl;
                    emit needStopCar();
                    m_car_stopped = true;
                    m_detection_frame_count = 1;
                    m_continuous_results.clear();

                    // 750ms后开始连续检测
                    QTimer::singleShot(750, this, &DetectionWorker::performDetection);
                }
            }
        }
        else
        {
            // 继续前进检测
            QTimer::singleShot(30, this, &DetectionWorker::performDetection);
        }
    }
    else
    {
        // 停车后连续检测
        m_continuous_results.push_back(result);

        std::cout << "    停车第 " << m_detection_frame_count << " 帧检测到 "
            << result.pickable_num << " 个目标" << std::endl;

        if (m_detection_frame_count < num_continuous_detection)
        {
            // 还需要继续检测
            m_detection_frame_count++;
            QTimer::singleShot(60, this, &DetectionWorker::performDetection);
        }
        else
        {
            // 处理连续检测结果
            DetectionResult merged_result = deal_continuous_result(m_continuous_results);

            std::cout << "    停车连续检测到 " << merged_result.pickable_num << " 个目标" << std::endl;

            if (merged_result.pickable_num > 0)
            {
                std::cout << "确认有目标，开始采摘" << std::endl;

                // 打印所有state=4的目标详细信息 
                cout << "\n╔══════════════════════════════════════════════════════════════════════════════╗" << endl;
                cout << "║              最终可采摘目标详细信息 (State=4)                              ║" << endl;
                cout << "╚══════════════════════════════════════════════════════════════════════════════╝" << endl;

                for (int i = 0; i < merged_result.stem_num; i++)
                {
                    if (i >= merged_result.stem_state.size() || merged_result.stem_state[i] != 4)
                        continue;

                    cout << "\n╔══════════════════════════════════════════════════════════════════════════════╗" << endl;
                    cout << "\n┌──────────────────────────────────────────────────────────────────────────────┐" << endl;
                    cout << "│ 目标：" << (i + 1) << " / " << merged_result.pickable_num << endl;
                    cout << "├──────────────────────────────────────────────────────────────────────────────┤" << endl;

                    // 2D 方向
                    if (i < merged_result.stem_direction.size())
                        cout << "│  图像stem_direction: " << merged_result.stem_direction[i]
                        << " (-1:左, 0:垂直, 1:右)" << endl;

                    // 深度信息
                    if (i < merged_result.pick_point_depth_real.size())
                        cout << "│   pick_point_depth_real: " << (merged_result.pick_point_depth_real[i] / 4.0f)
                        << " mm" << endl;

                    // 3D 坐标
                    if (i < merged_result.robot_pick_points.size()) {
                        cv::Point3f p = merged_result.robot_pick_points[i];
                        cout << "│  机械臂坐标(m): X:" << p.x << ", Y:" << p.y << ", Z:" << p.z << endl;
                    }

                    // 旋转角度
                    if (i < merged_result.end_tool_rotate_angle.size())
                        cout << "│  Roll角: " << merged_result.end_tool_rotate_angle[i] << "°" << endl;

                    if (i < merged_result.end_tool_rotate_angle_1.size())
                        cout << "│  Yaw角(机械臂系): " << merged_result.end_tool_rotate_angle_1[i] << "°" << endl;

                    if (i < merged_result.end_tool_rotate_angle_1_camera.size())
                        cout << "│  Yaw角(相机系): " << merged_result.end_tool_rotate_angle_1_camera[i] << "°" << endl;

                    if (i < merged_result.end_tool_rotate_angle_1_camera_depth_model.size())
                        cout << "│  Yaw角(相机系-深度模型): " << merged_result.end_tool_rotate_angle_1_camera_depth_model[i] << "°" << endl;

                    // 角度来源
                    if (i < merged_result.angle_source.size()) {
                        string source = (merged_result.angle_source[i] == 0) ? "原始深度图" :
                            (merged_result.angle_source[i] == 1) ? "深度估计模型" : "无效";
                        cout << "│  角度来源: " << source << endl;
                    }

                    // 机械臂方向
                    if (i < merged_result.robot_stem_direction.size())
                        cout << "│  stem_direction: " << merged_result.robot_stem_direction[i]
                        << " (-1:左, 0:中, 1:右, 2:垂直)" << endl;

                    cout << "└──────────────────────────────────────────────────────────────────────────────┘" << endl;
                }

                cout << "\n╔══════════════════════════════════════════════════════════════════════════════╗" << endl;
                cout << "║  共计 " << merged_result.pickable_num << " 个可采摘目标                     ║" << endl;
                cout << "╚══════════════════════════════════════════════════════════════════════════════╝\n" << endl;


                // 情况B后清理抑制状态 
                clearSuppressState();
                clearSuppressState();

                m_running = false;
                emit needPicking(merged_result);
            }

            else
            {
                // ⭐⭐⭐ 情况A：无目标 ⭐⭐⭐
                // 检查是否为单次模式
                if (m_once_mode)
                {
                    // 单次模式：直接结束，不继续前进
                    m_running = false;

                    // 重置状态（不发送移动信号）
                    m_car_stopped = false;
                    m_detection_frame_count = 0;
                    m_continuous_results.clear();

                    // 不继续检测，任务结束
                }
                else
                {
                    // 正常模式：记录时间戳，继续前进
                    qint64 current_time = m_global_timer.elapsed();
                    m_stop_no_target_timestamps.push_back(current_time);

                    // 重置状态并继续前进
                    m_car_stopped = false;
                    m_detection_frame_count = 0;
                    m_continuous_results.clear();
                    emit needMoveCar();

                    QTimer::singleShot(30, this, &DetectionWorker::performDetection);
                }
            }
        }
    }
}

DetectionResult DetectionWorker::deal_continuous_result(const std::vector<DetectionResult>& results)
{
    DetectionResult merged;

    if (results.empty())
    {
        merged.stem_num = 0;
        merged.tomato_num = 0;
        merged.pickable_num = 0;
        return merged;
    }

    // ============================================================================
    // 策略：合并所有帧中 state=4 的目标，去除重复
    // ============================================================================

    struct StemCandidate
    {
        Boxes box;
        float conf;
        int class_id;
        int state;
        int direction;
        Point pick_point;
        Point auxiliary_point;
        Point up_point;
        Point down_point;
        uint16_t pick_depth;
        uint16_t dilate_depth;
        double rotate_angle;
        double rotate_angle_1;
        double rotate_angle_1_camera;
        double rotate_angle_1_camera_depth_model;
        int angle_source;
        uint16_t depth_real;
        cv::Point3f robot_pos;
        int robot_direction;
        int detection_count;
        float total_conf;
    };

    std::vector<StemCandidate> candidates;

    // 收集所有可采摘目标
    for (size_t frame_idx = 0; frame_idx < results.size(); frame_idx++)
    {
        const DetectionResult& r = results[frame_idx];

        for (int i = 0; i < r.stem_num; i++)
        {
            if (i >= r.stem_state.size() || r.stem_state[i] != 4)
                continue;

            StemCandidate candidate;
            candidate.box = r.stem_boxes[i];
            candidate.conf = r.stem_confidences[i];
            candidate.class_id = r.stem_class_ids[i];
            candidate.state = r.stem_state[i];
            candidate.direction = r.stem_direction[i];
            candidate.pick_point = r.pick_points[i];
            candidate.auxiliary_point = r.auxiliary_points[i];
            candidate.up_point = r.up_points[i];
            candidate.down_point = r.down_points[i];
            candidate.pick_depth = r.pick_point_depth[i];
            candidate.dilate_depth = r.second_dilate_mask_mean_depth[i];
            candidate.rotate_angle = r.end_tool_rotate_angle[i];
            candidate.rotate_angle_1 = r.end_tool_rotate_angle_1[i];
            candidate.rotate_angle_1_camera = r.end_tool_rotate_angle_1_camera[i];
            candidate.rotate_angle_1_camera_depth_model = r.end_tool_rotate_angle_1_camera_depth_model[i];
            candidate.angle_source = r.angle_source[i];
            candidate.depth_real = r.pick_point_depth_real[i];
            candidate.robot_pos = r.robot_pick_points[i];
            candidate.robot_direction = r.robot_stem_direction[i];
            candidate.detection_count = 1;
            candidate.total_conf = candidate.conf;

            candidates.push_back(candidate);
        }
    }

    std::cout << "收集到 " << candidates.size() << " 个候选目标" << std::endl;

    if (candidates.empty())
    {
        merged.stem_num = 0;
        merged.tomato_num = 0;
        merged.pickable_num = 0;
        merged.original_image = results.back().original_image;
        return merged;
    }

    // 去重合并
    std::vector<StemCandidate> unique_candidates;
    std::vector<bool> merged_flags(candidates.size(), false);

    auto calculate_iou = [](const Boxes& a, const Boxes& b) -> float {
        float x1 = std::max(a.box.x, b.box.x);
        float y1 = std::max(a.box.y, b.box.y);
        float x2 = std::min(a.box.z, b.box.z);
        float y2 = std::min(a.box.w, b.box.w);

        if (x2 < x1 || y2 < y1) return 0.0f;

        float intersection = (x2 - x1) * (y2 - y1);
        float area_a = (a.box.z - a.box.x) * (a.box.w - a.box.y);
        float area_b = (b.box.z - b.box.x) * (b.box.w - b.box.y);
        float union_area = area_a + area_b - intersection;

        return union_area > 0 ? intersection / union_area : 0.0f;
    };

    auto calculate_distance = [](const Point& a, const Point& b) -> float {
        int dx = a.x - b.x;
        int dy = a.y - b.y;
        return std::sqrt(dx * dx + dy * dy);
    };

    const float IOU_THRESHOLD = 0.3f;
    const float DISTANCE_THRESHOLD = 30.0f;

    for (size_t i = 0; i < candidates.size(); i++)
    {
        if (merged_flags[i]) continue;

        StemCandidate merged_candidate = candidates[i];

        for (size_t j = i + 1; j < candidates.size(); j++)
        {
            if (merged_flags[j]) continue;

            float iou = calculate_iou(candidates[i].box, candidates[j].box);
            float dist = calculate_distance(candidates[i].pick_point, candidates[j].pick_point);

            if (iou > IOU_THRESHOLD || dist < DISTANCE_THRESHOLD)
            {
                merged_candidate.total_conf += candidates[j].conf;
                merged_candidate.detection_count++;
                merged_flags[j] = true;

                if (candidates[j].conf > merged_candidate.conf)
                {
                    float saved_total_conf = merged_candidate.total_conf;
                    int saved_count = merged_candidate.detection_count;

                    merged_candidate.box = candidates[j].box;
                    merged_candidate.conf = candidates[j].conf;
                    merged_candidate.class_id = candidates[j].class_id;
                    merged_candidate.state = candidates[j].state;
                    merged_candidate.direction = candidates[j].direction;
                    merged_candidate.pick_point = candidates[j].pick_point;
                    merged_candidate.auxiliary_point = candidates[j].auxiliary_point;
                    merged_candidate.up_point = candidates[j].up_point;
                    merged_candidate.down_point = candidates[j].down_point;
                    merged_candidate.pick_depth = candidates[j].pick_depth;
                    merged_candidate.dilate_depth = candidates[j].dilate_depth;
                    merged_candidate.rotate_angle = candidates[j].rotate_angle;
                    merged_candidate.rotate_angle_1 = candidates[j].rotate_angle_1;
                    merged_candidate.rotate_angle_1_camera = candidates[j].rotate_angle_1_camera;
                    merged_candidate.rotate_angle_1_camera_depth_model = candidates[j].rotate_angle_1_camera_depth_model;
                    merged_candidate.angle_source = candidates[j].angle_source;
                    merged_candidate.depth_real = candidates[j].depth_real;
                    merged_candidate.robot_pos = candidates[j].robot_pos;
                    merged_candidate.robot_direction = candidates[j].robot_direction;

                    merged_candidate.total_conf = saved_total_conf;
                    merged_candidate.detection_count = saved_count;
                }
            }
        }

        unique_candidates.push_back(merged_candidate);
    }

    std::cout << "去重后剩余 " << unique_candidates.size() << " 个唯一目标" << std::endl;

    // 构建最终结果
    merged.stem_num = unique_candidates.size();
    merged.pickable_num = unique_candidates.size();
    merged.tomato_num = 0;

    for (const auto& candidate : unique_candidates)
    {
        merged.stem_boxes.push_back(candidate.box);
        merged.stem_confidences.push_back(candidate.total_conf / candidate.detection_count);
        merged.stem_class_ids.push_back(candidate.class_id);
        merged.stem_state.push_back(4);
        merged.stem_direction.push_back(candidate.direction);
        merged.pick_points.push_back(candidate.pick_point);
        merged.auxiliary_points.push_back(candidate.auxiliary_point);
        merged.up_points.push_back(candidate.up_point);
        merged.down_points.push_back(candidate.down_point);
        merged.pick_point_depth.push_back(candidate.pick_depth);
        merged.second_dilate_mask_mean_depth.push_back(candidate.dilate_depth);
        merged.end_tool_rotate_angle.push_back(candidate.rotate_angle);
        merged.end_tool_rotate_angle_1.push_back(candidate.rotate_angle_1);
        merged.end_tool_rotate_angle_1_camera.push_back(candidate.rotate_angle_1_camera);
        merged.end_tool_rotate_angle_1_camera_depth_model.push_back(candidate.rotate_angle_1_camera_depth_model);
        merged.angle_source.push_back(candidate.angle_source);
        merged.pick_point_depth_real.push_back(candidate.depth_real);
        merged.robot_pick_points.push_back(candidate.robot_pos);
        merged.robot_stem_direction.push_back(candidate.robot_direction);

        std::cout << "  目标 #" << merged.stem_boxes.size()
            << " - 出现次数:" << candidate.detection_count
            << ", 平均置信度:" << (candidate.total_conf / candidate.detection_count)
            << ", 位置:(" << candidate.robot_pos.x << ", "
            << candidate.robot_pos.y << ", " << candidate.robot_pos.z << ")" << std::endl;
    }

    merged.original_image = results.back().original_image;

    return merged;
}


void DetectionWorker::setOnceMode(bool once_mode)
{
    m_once_mode = once_mode;
    std::cout << "检测模式设置为: " << (once_mode ? "单次模式" : "连续模式") << std::endl;
}

