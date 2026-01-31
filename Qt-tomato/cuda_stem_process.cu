#include "cuda_stem_process.h"
#include <climits>

__device__ int d_thin_change_flag;
static const int kSearchDistance = 10;  // 采样骨架上下点的步长

// ========================= 第一次：椭圆膨胀 =========================
__global__ void dilateMaskKernel_optimized(
    const uint8_t* masks_in,
    uint8_t* masks_out,
    const Boxes* boxes,
    int result_num,
    int width,
    int height,
    int kernel_width,
    int kernel_height)
{
    int x = threadIdx.x + blockIdx.x * blockDim.x;
    int y = threadIdx.y + blockIdx.y * blockDim.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;

    int mask_offset = mask_id * width * height;
    int out_idx = mask_offset + y * width + x;

    float4 box = boxes[mask_id].box;
    int xmin = (int)box.x, ymin = (int)box.y, xmax = (int)box.z, ymax = (int)box.w;

    if (x < xmin || x > xmax || y < ymin || y > ymax) {
        masks_out[out_idx] = masks_in[out_idx];
        return;
    }

    int half_kx = max(1, kernel_width >> 1);
    int half_ky = max(1, kernel_height >> 1);
    uint8_t max_val = 0;

    int start_x = max(x - half_kx, xmin);
    int end_x = min(x + half_kx, xmax);
    int start_y = max(y - half_ky, ymin);
    int end_y = min(y + half_ky, ymax);

    float a_sq = (float)(half_kx * half_kx);
    float b_sq = (float)(half_ky * half_ky);
    if (a_sq < 0.1f) a_sq = 0.1f;
    if (b_sq < 0.1f) b_sq = 0.1f;

    for (int ny = start_y; ny <= end_y; ++ny) {
        int row_offset = mask_offset + ny * width;
        for (int nx = start_x; nx <= end_x; ++nx) {
            float dx = (float)(nx - x);
            float dy = (float)(ny - y);
            float ellipse_val = (dx * dx) / a_sq + (dy * dy) / b_sq;
            if (ellipse_val <= 1.0f) {
                uint8_t v = masks_in[row_offset + nx];
                max_val = (v > max_val) ? v : max_val;
            }
        }
    }
    masks_out[out_idx] = max_val;
}

// ========================= 细化（Zhang-Suen 两步） =========================
__global__ void thinningMarkKernel_optimized(
    const uint8_t* mask_in,
    uint8_t* del_mask,
    const Boxes* boxes,
    int width,
    int height,
    int result_num,
    int step)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;

    int offset = mask_id * width * height;
    int idx = offset + y * width + x;

    float4 box = boxes[mask_id].box;
    int xmin = (int)box.x, ymin = (int)box.y, xmax = (int)box.z, ymax = (int)box.w;

    if (x < xmin || x > xmax || y < ymin || y > ymax) {
        del_mask[idx] = 0; return;
    }

    uint8_t v = mask_in[idx];
    if (v == 0) { del_mask[idx] = 0; return; }

    int nbr[8];
    int row_offsets[3] = { offset + (y - 1) * width, offset + y * width, offset + (y + 1) * width };
    nbr[0] = (y > ymin) ? (mask_in[row_offsets[0] + x] ? 1 : 0) : 0;
    nbr[1] = (y > ymin && x < xmax) ? (mask_in[row_offsets[0] + x + 1] ? 1 : 0) : 0;
    nbr[2] = (x < xmax) ? (mask_in[row_offsets[1] + x + 1] ? 1 : 0) : 0;
    nbr[3] = (y < ymax&& x < xmax) ? (mask_in[row_offsets[2] + x + 1] ? 1 : 0) : 0;
    nbr[4] = (y < ymax) ? (mask_in[row_offsets[2] + x] ? 1 : 0) : 0;
    nbr[5] = (y < ymax&& x > xmin) ? (mask_in[row_offsets[2] + x - 1] ? 1 : 0) : 0;
    nbr[6] = (x > xmin) ? (mask_in[row_offsets[1] + x - 1] ? 1 : 0) : 0;
    nbr[7] = (y > ymin && x > xmin) ? (mask_in[row_offsets[0] + x - 1] ? 1 : 0) : 0;

    int N = nbr[0] + nbr[1] + nbr[2] + nbr[3] + nbr[4] + nbr[5] + nbr[6] + nbr[7];
    if (N < 2 || N > 6) { del_mask[idx] = 0; return; }

    int transitions = 0;
#pragma unroll
    for (int i = 0; i < 8; ++i) transitions += (nbr[i] == 0 && nbr[(i + 1) & 7] == 1);
    if (transitions != 1) { del_mask[idx] = 0; return; }

    int prod024 = nbr[0] * nbr[2] * nbr[4];
    int prod246 = nbr[2] * nbr[4] * nbr[6];
    int prod026 = nbr[0] * nbr[2] * nbr[6];
    int prod046 = nbr[0] * nbr[4] * nbr[6];
    bool ok = (step == 0) ? (prod024 == 0 && prod246 == 0) : (prod026 == 0 && prod046 == 0);

    if (ok) { del_mask[idx] = 1; atomicExch(&d_thin_change_flag, 1); }
    else { del_mask[idx] = 0; }
}

__global__ void thinningApplyKernel_optimized(
    uint8_t* mask_io,
    const uint8_t* del_mask,
    int width,
    int height,
    int result_num)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;
    int idx = mask_id * width * height + y * width + x;
    mask_io[idx] = mask_io[idx] * (1 - del_mask[idx]);
}

// ========================= 候选/采摘点/辅助点 =========================
__global__ void findCandidatePointsKernel(
    const uint8_t* thin_mask,
    const Boxes* boxes,
    int result_num,
    int width,
    int height,
    Point* candidate_points,
    int* candidate_count,
    int max_candidates_per_mask)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;

    float4 box = boxes[mask_id].box;
    int xmin = (int)box.x, ymin = (int)box.y, xmax = (int)box.z, ymax = (int)box.w;
    if (x < xmin || x > xmax || y < ymin || y > ymax) return;

    int mask_offset = mask_id * width * height;
    int idx = mask_offset + y * width + x;

    if (thin_mask[idx]) {
        int pos = atomicAdd(&candidate_count[mask_id], 1);
        if (pos < max_candidates_per_mask) {
            int candidate_idx = mask_id * max_candidates_per_mask + pos;
            candidate_points[candidate_idx].x = x;
            candidate_points[candidate_idx].y = y;
        }
    }
}

__global__ void selectOptimalPickingPointKernel(
    const Point* candidate_points,
    const int* candidate_count,
    int result_num,
    int max_candidates_per_mask,
    Point* pick_points,
    int* stem_state_gpu,
    Point* highest_points,
    Point* auxiliary_points)
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    int current_state = stem_state_gpu[mask_id];
    if (current_state == 0) {
        pick_points[mask_id] = { -1, -1 };
        highest_points[mask_id] = { -1, -1 };
        auxiliary_points[mask_id] = { -1, -1 };
        return;
    }

    int count = candidate_count[mask_id];
    if (count == 0) {
        pick_points[mask_id] = { -1, -1 };
        highest_points[mask_id] = { -1, -1 };
        auxiliary_points[mask_id] = { -1, -1 };
        stem_state_gpu[mask_id] = 2;
        return;
    }

    count = min(count, max_candidates_per_mask);
    int base_idx = mask_id * max_candidates_per_mask;

    Point highest_point = { -1, -1 };
    for (int i = 0; i < count; ++i) {
        Point pt = candidate_points[base_idx + i];
        if (highest_point.y == -1 || pt.y < highest_point.y) highest_point = pt;
    }
    highest_points[mask_id] = highest_point;

    Point leftmost_point = { -1, -1 }, rightmost_point = { -1, -1 };
    int max_left_dist = -1, max_right_dist = -1;
    for (int i = 0; i < count; ++i) {
        Point pt = candidate_points[base_idx + i];
        int dx = pt.x - highest_point.x;
        int dy = pt.y - highest_point.y;
        int dist = abs(dx) + abs(dy);
        if (pt.x < highest_point.x) {
            if (dist > max_left_dist) { max_left_dist = dist; leftmost_point = pt; }
        }
        else if (pt.x > highest_point.x) {
            if (dist > max_right_dist) { max_right_dist = dist; rightmost_point = pt; }
        }
    }

    Point target_point = highest_point;
    bool use_left = (max_left_dist > max_right_dist);
    if (use_left && leftmost_point.x != -1) target_point = leftmost_point;
    else if (rightmost_point.x != -1) target_point = rightmost_point;

    int mid_x = (highest_point.x + target_point.x) >> 1;
    int mid_y = (highest_point.y + target_point.y) >> 1;

    Point best_pick_point = highest_point;
    int min_dist_to_mid = INT_MAX;
    for (int i = 0; i < count; ++i) {
        Point pt = candidate_points[base_idx + i];
        bool in_correct_half = use_left ? (pt.x <= highest_point.x) : (pt.x >= highest_point.x);
        if (in_correct_half) {
            int dx = pt.x - mid_x, dy = pt.y - mid_y;
            int d = abs(dx) + abs(dy);
            if (d < min_dist_to_mid) { min_dist_to_mid = d; best_pick_point = pt; }
        }
    }
    pick_points[mask_id] = best_pick_point;

    // 辅助点（同侧最低）
    Point lowest_point = { -1, -1 };
    bool pick_on_left = (best_pick_point.x < highest_point.x);
    for (int i = 0; i < count; ++i) {
        Point pt = candidate_points[base_idx + i];
        bool pt_on_left = (pt.x < highest_point.x);
        bool same_side = (pick_on_left == pt_on_left) || (pt.x == highest_point.x);
        if (same_side) {
            if (lowest_point.y == -1 || pt.y > lowest_point.y) lowest_point = pt;
        }
    }
    if (lowest_point.x == -1) lowest_point = best_pick_point;

    int s1w = abs(best_pick_point.x - highest_point.x);
    int s1h = abs(best_pick_point.y - highest_point.y);
    int s2w = abs(lowest_point.x - best_pick_point.x);
    int s2h = abs(lowest_point.y - best_pick_point.y);
    s1w = max(1, s1w); s1h = max(1, s1h); s2w = max(1, s2w); s2h = max(1, s2h);

    int s1_hw = s1h * 1000 / s1w;
    int s1_wh = s1w * 1000 / s1h;
    int s2_hw = s2h * 1000 / s2w;
    int s2_wh = s2w * 1000 / s2h;

    int max_ratio = s1_hw; bool use_highest = true;
    if (s1_wh > max_ratio) { max_ratio = s1_wh; use_highest = true; }
    if (s2_hw > max_ratio) { max_ratio = s2_hw; use_highest = false; }
    if (s2_wh > max_ratio) { max_ratio = s2_wh; use_highest = false; }

    auxiliary_points[mask_id] = use_highest ? highest_point : lowest_point;
    stem_state_gpu[mask_id] = 3;
}

// ========================= 可视化叠加 =========================
__global__ void draw_mask_and_skeleton_kernel_optimized(
    const uint8_t* orig_mask,
    const uint8_t* thin_mask,
    uint8_t* img,
    int width,
    int height,
    int result_num,
    const Boxes* boxes,
    const float* color_table,
    const int* class_ids,
    float alpha)
{
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;

    int mask_idx = mask_id * width * height + y * width + x;
    int pixel_idx = (y * width + x) * 3;

    int class_id = class_ids[mask_id];
    float3 color = make_float3(
        color_table[class_id * 3 + 0],
        color_table[class_id * 3 + 1],
        color_table[class_id * 3 + 2]);

    uint8_t orig_val = orig_mask[mask_idx];
    uint8_t thin_val = thin_mask[mask_idx];

    if (orig_val || thin_val) {
        float3 orig_color = make_float3(img[pixel_idx + 0], img[pixel_idx + 1], img[pixel_idx + 2]);
        float3 final_color;
        if (thin_val) {
            final_color = make_float3(0.f, 0.f, 255.f);  // 蓝色（BGR，显示骨架）
        }
        else {
            final_color = make_float3(
                orig_color.x * (1 - alpha) + color.x * 255.f * alpha,
                orig_color.y * (1 - alpha) + color.y * 255.f * alpha,
                orig_color.z * (1 - alpha) + color.z * 255.f * alpha);
        }
        img[pixel_idx + 0] = (uint8_t)final_color.x;
        img[pixel_idx + 1] = (uint8_t)final_color.y;
        img[pixel_idx + 2] = (uint8_t)final_color.z;
    }
}

// ========================= 二次膨胀半径：由采摘点在首次膨胀mask的 d1/d2 自适配 =========================
__global__ void compute_span_from_pick_kernel(
    const uint8_t* first_dilate_mask,
    const Boxes* boxes,
    const Point* pick_points,
    const int* stem_state,
    int result_num,
    int width,
    int height,
    int* out_half_k)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= result_num) return;

    out_half_k[i] = 0;
    if (stem_state[i] != 3) return;

    Point p = pick_points[i];
    if (p.x < 0 || p.y < 0 || p.x >= width || p.y >= height) return;

    float4 box = boxes[i].box;
    int xmin = max(0, (int)box.x), ymin = max(0, (int)box.y);
    int xmax = min(width - 1, (int)box.z);
    int ymax = min(height - 1, (int)box.w);

    int base = i * width * height;
    int idx0 = base + p.y * width + p.x;
    if (first_dilate_mask[idx0] == 0) return;

    int left = 0;
    for (int x = p.x - 1; x >= xmin; --x) {
        if (first_dilate_mask[base + p.y * width + x] > 0) left++;
        else break;
    }
    int right = 0;
    for (int x = p.x + 1; x <= xmax; ++x) {
        if (first_dilate_mask[base + p.y * width + x] > 0) right++;
        else break;
    }
    int d1 = left + 1 + right;

    int up = 0;
    for (int y = p.y - 1; y >= ymin; --y) {
        if (first_dilate_mask[base + y * width + p.x] > 0) up++;
        else break;
    }
    int down = 0;
    for (int y = p.y + 1; y <= ymax; ++y) {
        if (first_dilate_mask[base + y * width + p.x] > 0) down++;
        else break;
    }
    int d2 = up + 1 + down;

    int d_sel = (d1 > d2) ? d2 : d1;
    int half_k = max(1, d_sel / 4);
    half_k = min(half_k, 40);
    out_half_k[i] = half_k;
}

// ========================= 骨架自适应椭圆二膨胀 =========================
__global__ void dilate_skeleton_per_mask_kernel(
    const uint8_t* thin_in,
    uint8_t* thin_out,
    const Boxes* boxes,
    const int* half_k_per_mask,
    int result_num,
    int width,
    int height)
{
    int x = threadIdx.x + blockIdx.x * blockDim.x;
    int y = threadIdx.y + blockIdx.y * blockDim.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;

    int mask_offset = mask_id * width * height;
    int out_idx = mask_offset + y * width + x;

    float4 box = boxes[mask_id].box;
    int xmin = (int)box.x, ymin = (int)box.y, xmax = (int)box.z, ymax = (int)box.w;

    if (x < xmin || x > xmax || y < ymin || y > ymax) return;

    int half_k = half_k_per_mask[mask_id];
    if (half_k <= 0) { thin_out[out_idx] = 0; return; }

    int half_kx = half_k;
    int half_ky = half_k;

    uint8_t max_val = 0;

    int start_x = max(x - half_kx, xmin);
    int end_x = min(x + half_kx, xmax);
    int start_y = max(y - half_ky, ymin);
    int end_y = min(y + half_ky, ymax);

    float a_sq = (float)(half_kx * half_kx);
    float b_sq = (float)(half_ky * half_ky);
    if (a_sq < 0.1f) a_sq = 0.1f;
    if (b_sq < 0.1f) b_sq = 0.1f;

    for (int ny = start_y; ny <= end_y; ++ny) {
        int row_offset = mask_offset + ny * width;
        for (int nx = start_x; nx <= end_x; ++nx) {
            float dx = (float)(nx - x);
            float dy = (float)(ny - y);
            float ellipse_val = (dx * dx) / a_sq + (dy * dy) / b_sq;
            if (ellipse_val <= 1.0f) {
                uint8_t v = thin_in[row_offset + nx];
                max_val = (v > max_val) ? v : max_val;
            }
        }
    }
    thin_out[out_idx] = max_val;
}

// ========================= 从采摘点沿骨架找上下点 =========================
__global__ void find_nearby_skeleton_points_kernel(
    const uint8_t* thin_mask,
    const Boxes* boxes,
    const Point* pick_points,
    const Point* highest_points,
    const int* stem_state,
    int result_num,
    int width,
    int height,
    int search_distance,
    Point* up_points,
    Point* down_points)
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    up_points[mask_id] = { -1, -1 };
    down_points[mask_id] = { -1, -1 };

    if (stem_state[mask_id] != 3) return;

    Point pick_point = pick_points[mask_id];
    Point highest_point = highest_points[mask_id];

    if (pick_point.x < 0 || pick_point.y < 0 ||
        pick_point.x >= width || pick_point.y >= height ||
        highest_point.x < 0 || highest_point.y < 0) {
        return;
    }

    float4 box = boxes[mask_id].box;
    int xmin = max(0, (int)box.x), ymin = max(0, (int)box.y);
    int xmax = min(width - 1, (int)box.z);
    int ymax = min(height - 1, (int)box.w);

    int mask_offset = mask_id * width * height;

    int pick_idx = mask_offset + pick_point.y * width + pick_point.x;
    if (thin_mask[pick_idx] == 0) return;

    // 存储四个方向的搜索结果
    Point up_candidate = { -1, -1 };
    Point down_candidate = { -1, -1 };
    Point left_candidate = { -1, -1 };
    Point right_candidate = { -1, -1 };

    int up_dist = 0, down_dist = 0, left_dist = 0, right_dist = 0;

    // 向上搜索
    Point current = pick_point;
    for (int step = 0; step < search_distance; ++step) {
        if (current.y <= highest_point.y) {
            up_candidate = highest_point;
            up_dist = abs(highest_point.y - pick_point.y);
            break;
        }
        int next_y = current.y - 1;
        if (next_y < ymin) break;

        Point candidates[5] = {
            {current.x, next_y},        // 正上
            {current.x - 1, next_y},    // 左上
            {current.x + 1, next_y},    // 右上
            {current.x - 1, current.y}, // 正左
            {current.x + 1, current.y}  // 正右
        };
        bool found = false;
        for (int i = 0; i < 5; ++i) {
            Point cand = candidates[i];
            if (cand.x >= xmin && cand.x <= xmax && cand.y >= ymin && cand.y <= ymax) {
                int idx = mask_offset + cand.y * width + cand.x;
                if (thin_mask[idx] > 0) {
                    up_candidate = cand;
                    up_dist = abs(cand.y - pick_point.y) + abs(cand.x - pick_point.x);
                    current = cand;
                    found = true;
                    break;
                }
            }
        }
        if (!found) break;
    }

    // 向下搜索
    current = pick_point;
    for (int step = 0; step < search_distance; ++step) {
        int next_y = current.y + 1;
        if (next_y > ymax) break;

        Point candidates[5] = {
            {current.x, next_y},        // 正下
            {current.x - 1, next_y},    // 左下
            {current.x + 1, next_y},    // 右下
            {current.x - 1, current.y}, // 正左
            {current.x + 1, current.y}  // 正右
        };
        bool found = false;
        for (int i = 0; i < 5; ++i) {
            Point cand = candidates[i];
            if (cand.x >= xmin && cand.x <= xmax && cand.y >= ymin && cand.y <= ymax) {
                int idx = mask_offset + cand.y * width + cand.x;
                if (thin_mask[idx] > 0) {
                    down_candidate = cand;
                    down_dist = abs(cand.y - pick_point.y) + abs(cand.x - pick_point.x);
                    current = cand;
                    found = true;
                    break;
                }
            }
        }
        if (!found) break;
    }

    // 向左搜索 (不能超过最高点的左边界)
    current = pick_point;
    int left_limit = (highest_point.x < pick_point.x) ? highest_point.x - 1 : xmin;
    for (int step = 0; step < search_distance; ++step) {
        if (current.x <= left_limit) break;
        int next_x = current.x - 1;
        if (next_x < xmin) break;

        Point candidates[5] = {
            {next_x, current.y},        // 正左
            {next_x, current.y - 1},    // 左上
            {next_x, current.y + 1},    // 左下
            {current.x, current.y - 1}, // 正上
            {current.x, current.y + 1}  // 正下
        };
        bool found = false;
        for (int i = 0; i < 5; ++i) {
            Point cand = candidates[i];
            if (cand.x >= xmin && cand.x <= xmax && cand.y >= ymin && cand.y <= ymax) {
                int idx = mask_offset + cand.y * width + cand.x;
                if (thin_mask[idx] > 0) {
                    left_candidate = cand;
                    left_dist = abs(cand.y - pick_point.y) + abs(cand.x - pick_point.x);
                    current = cand;
                    found = true;
                    break;
                }
            }
        }
        if (!found) break;
    }

    // 向右搜索 (不能超过最高点的右边界)
    current = pick_point;
    int right_limit = (highest_point.x > pick_point.x) ? highest_point.x + 1 : xmax;
    for (int step = 0; step < search_distance; ++step) {
        if (current.x >= right_limit) break;
        int next_x = current.x + 1;
        if (next_x > xmax) break;

        Point candidates[5] = {
            {next_x, current.y},        // 正右
            {next_x, current.y - 1},    // 右上
            {next_x, current.y + 1},    // 右下
            {current.x, current.y - 1}, // 正上
            {current.x, current.y + 1}  // 正下
        };
        bool found = false;
        for (int i = 0; i < 5; ++i) {
            Point cand = candidates[i];
            if (cand.x >= xmin && cand.x <= xmax && cand.y >= ymin && cand.y <= ymax) {
                int idx = mask_offset + cand.y * width + cand.x;
                if (thin_mask[idx] > 0) {
                    right_candidate = cand;
                    right_dist = abs(cand.y - pick_point.y) + abs(cand.x - pick_point.x);
                    current = cand;
                    found = true;
                    break;
                }
            }
        }
        if (!found) break;
    }

    // 确定最终的上下点
    Point best_up_point = { -1, -1 };
    Point best_down_point = { -1, -1 };
    int max_up_dist = -1;
    int max_down_dist = -1;

    // 检查上方点
    if (up_candidate.y != -1 && up_candidate.y < pick_point.y) {
        if (up_dist > max_up_dist) {
            max_up_dist = up_dist;
            best_up_point = up_candidate;
        }
    }

    // 检查左方点
    if (left_candidate.y != -1 && left_candidate.y < pick_point.y) {
        if (left_dist > max_up_dist) {
            max_up_dist = left_dist;
            best_up_point = left_candidate;
        }
    }

    // 检查右方点
    if (right_candidate.y != -1 && right_candidate.y < pick_point.y) {
        if (right_dist > max_up_dist) {
            max_up_dist = right_dist;
            best_up_point = right_candidate;
        }
    }

    // 检查下方点
    if (down_candidate.y != -1 && down_candidate.y > pick_point.y) {
        if (down_dist > max_down_dist) {
            max_down_dist = down_dist;
            best_down_point = down_candidate;
        }
    }

    // 检查左方点（如果y坐标大于采摘点）
    if (left_candidate.y != -1 && left_candidate.y > pick_point.y)
    {
        if (left_dist > max_down_dist) {
            max_down_dist = left_dist;
            best_down_point = left_candidate;
        }
    }

    // 检查右方点（如果y坐标大于采摘点）
    if (right_candidate.y != -1 && right_candidate.y > pick_point.y)
    {
        if (right_dist > max_down_dist) {
            max_down_dist = right_dist;
            best_down_point = right_candidate;
        }
    }

    // 设置最终结果
    up_points[mask_id] = best_up_point;
    down_points[mask_id] = best_down_point;
}

// ========================= 原始mask平均深度（并行累计 + 归约） =========================
__global__ void mean_depth_and_valid_ratio_accumulate_kernel(
    const uint8_t* result_mask_gpu,
    const uint16_t* depth_image_gpu,
    const Boxes* boxes,
    int result_num,
    int width,
    int height,
    int max_depth,
    unsigned long long* sum_per_mask,
    unsigned int* valid_count_per_mask,
    unsigned int* total_count_per_mask)
{
    int x = threadIdx.x + blockIdx.x * blockDim.x;
    int y = threadIdx.y + blockIdx.y * blockDim.y;
    int mask_id = blockIdx.z;
    if (x >= width || y >= height || mask_id >= result_num) return;

    float4 box = boxes[mask_id].box;
    int xmin = (int)box.x, ymin = (int)box.y, xmax = (int)box.z, ymax = (int)box.w;
    if (x < xmin || x > xmax || y < ymin || y > ymax) return;

    int mask_offset = mask_id * width * height;
    int mask_idx = mask_offset + y * width + x;
    int depth_idx = y * width + x;

    if (result_mask_gpu[mask_idx] > 0) {
        atomicAdd(&total_count_per_mask[mask_id], 1u);

        uint16_t d = depth_image_gpu[depth_idx];
        if (d > 0 && d < max_depth) {
            atomicAdd(&sum_per_mask[mask_id], (unsigned long long)d);
            atomicAdd(&valid_count_per_mask[mask_id], 1u);
        }
    }
}

__global__ void finalize_depth_stats_kernel(
    const unsigned long long* sum_per_mask,
    const unsigned int* valid_count_per_mask,
    const unsigned int* total_count_per_mask,
    int result_num,
    uint16_t* mean_depth_out,
    float* valid_ratio_out)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= result_num) return;

    unsigned int valid_c = valid_count_per_mask[i];
    unsigned int total_c = total_count_per_mask[i];

    if (valid_c > 0) {
        mean_depth_out[i] = (uint16_t)(sum_per_mask[i] / valid_c);
    }
    else {
        mean_depth_out[i] = 0;
    }

    if (total_c > 0) {
        valid_ratio_out[i] = (float)valid_c / (float)total_c;
    }
    else {
        valid_ratio_out[i] = 0.0f;
    }
}


// ========================= 采摘点深度读取 =========================
__global__ void pick_point_depth_kernel(
    const Point* pick_point_gpu,
    const int* stem_state_gpu,
    const uint16_t* depth_image_gpu,
    int result_num,
    int width,
    int height,
    uint16_t* pick_point_depth_gpu)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= result_num) return;

    if (stem_state_gpu[i] != 3) {
        pick_point_depth_gpu[i] = 0;
        return;
    }

    Point p = pick_point_gpu[i];
    if (p.x < 0 || p.y < 0 || p.x >= width || p.y >= height) {
        pick_point_depth_gpu[i] = 0;
        return;
    }

    // depth_image_gpu 是全图共享的
    int idx = p.y * width + p.x;
    pick_point_depth_gpu[i] = depth_image_gpu[idx];
}

// ========================= 采摘点5x5区域、二膨胀mask均值 =========================
__global__ void second_dilate_local_median_kernel(
    const uint8_t* second_dilate_mask_gpu,
    const uint16_t* depth_image_gpu,
    const Point* pick_point_gpu,
    const int* stem_state_gpu,
    const uint16_t* result_mask_mean_depth_gpu,
    int result_num,
    int width,
    int height,
    uint16_t* out_median)  // 输出改为中位数
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= result_num) return;

    out_median[i] = 0;
    if (stem_state_gpu[i] != 3) return;

    Point p = pick_point_gpu[i];
    if (p.x < 0 || p.y < 0 || p.x >= width || p.y >= height) return;

    uint16_t thr = result_mask_mean_depth_gpu[i];
    if (thr == 0) return;

    int xmin = max(0, p.x - 2);
    int ymin = max(0, p.y - 2);
    int xmax = min(width - 1, p.x + 2);
    int ymax = min(height - 1, p.y + 2);

    // 收集有效深度值（最多25个）
    uint16_t depths[25];
    int count = 0;
    int mask_offset = i * width * height;

    for (int y = ymin; y <= ymax; ++y) {
        for (int x = xmin; x <= xmax; ++x) {
            int mask_idx = mask_offset + y * width + x;
            int depth_idx = y * width + x;

            if (second_dilate_mask_gpu[mask_idx] > 0) {
                uint16_t d = depth_image_gpu[depth_idx];
                if (d > 0 && d < thr && count < 25) {
                    depths[count++] = d;
                }
            }
        }
    }

    if (count == 0) return;

    // 冒泡排序求中位数
    for (int i = 0; i < count - 1; i++) {
        for (int j = 0; j < count - i - 1; j++) {
            if (depths[j] > depths[j + 1]) {
                uint16_t temp = depths[j];
                depths[j] = depths[j + 1];
                depths[j + 1] = temp;
            }
        }
    }

    out_median[i] = depths[count / 2];
}


// ========================= 计算骨架左右端点 =========================
__global__ void find_left_right_points_kernel(
    const uint8_t* thin_mask,
    const Boxes* boxes,
    const int* stem_state,
    int result_num,
    int width,
    int height,
    Point* left_points,
    Point* right_points)
{
    int mask_id = blockIdx.x * blockDim.x + threadIdx.x;
    if (mask_id >= result_num) return;

    // 初始化为无效点
    left_points[mask_id] = { -1, -1 };
    right_points[mask_id] = { -1, -1 };

    // 只处理状态为3的stem（有采摘点的）
    if (stem_state[mask_id] != 3) return;

    float4 box = boxes[mask_id].box;
    int xmin = max(0, (int)box.x);
    int ymin = max(0, (int)box.y);
    int xmax = min(width - 1, (int)box.z);
    int ymax = min(height - 1, (int)box.w);

    int mask_offset = mask_id * width * height;

    Point leftmost = { -1, -1 };
    Point rightmost = { -1, -1 };

    // 遍历整个mask区域，查找骨架像素
    for (int y = ymin; y <= ymax; ++y) {
        for (int x = xmin; x <= xmax; ++x) {
            int idx = mask_offset + y * width + x;

            if (thin_mask[idx] > 0) {
                // 更新最左端点（x最小，如果x相同则y最小）
                if (leftmost.x == -1 || x < leftmost.x ||
                    (x == leftmost.x && y < leftmost.y)) {
                    leftmost.x = x;
                    leftmost.y = y;
                }

                // 更新最右端点（x最大，如果x相同则y最小）
                if (rightmost.x == -1 || x > rightmost.x ||
                    (x == rightmost.x && y < rightmost.y)) {
                    rightmost.x = x;
                    rightmost.y = y;
                }
            }
        }
    }

    left_points[mask_id] = leftmost;
    right_points[mask_id] = rightmost;
}

// ========================= 合并主流程 =========================
void cuda_stem_process(
    const uint8_t* result_mask_gpu,
    uint8_t* mask_dilate_gpu,
    uint8_t* mask_thin_gpu,
    uint8_t* del_mask_gpu,
    const Boxes* boxes_gpu,
    int result_num,
    int width,
    int height,
    int kernel_width,
    int kernel_height,
    uint8_t* original_img_gpu,
    float* color_gpu,
    int* class_ids_gpu,
    float alpha,
    const uint16_t* depth_image_gpu,
    uint16_t* pick_point_depth_gpu,
    uint16_t* result_mask_mean_depth_gpu,
    uint16_t* second_dilate_mask_median_depth_gpu,
    int max_depth,
    Point* pick_point_gpu,
    int* stem_state_gpu,
    Point* highest_point_gpu,
    Point* auxiliary_points_gpu,
    uint8_t* mask_second_dilate_gpu,
    Point* up_point_gpu,
    Point* down_point_gpu,
    bool compute_leftright_points,     
    Point* left_point_gpu,           
    Point* right_point_gpu,          
    float* stem_depth_valid_ratio_gpu,
    unsigned long long* d_stats_sum_gpu,      
    unsigned int* d_stats_valid_cnt_gpu,         
    unsigned int* d_stats_total_cnt_gpu,      
    cudaStream_t stream)
{
    if (result_num <= 0) return;

    // ===== 1) 第一次椭圆膨胀（对原始mask） =====
    dim3 block_dilate(32, 32);
    dim3 grid_dilate((width + block_dilate.x - 1) / block_dilate.x,
        (height + block_dilate.y - 1) / block_dilate.y,
        result_num);

    dilateMaskKernel_optimized << <grid_dilate, block_dilate, 0, stream >> > (
        result_mask_gpu, mask_dilate_gpu, boxes_gpu,
        result_num, width, height, kernel_width, kernel_height);

    // ===== 2) 并行累计原始mask平均深度 =====
    cudaMemsetAsync(d_stats_sum_gpu, 0, result_num * sizeof(unsigned long long), stream);
    cudaMemsetAsync(d_stats_valid_cnt_gpu, 0, result_num * sizeof(unsigned int), stream);
    cudaMemsetAsync(d_stats_total_cnt_gpu, 0, result_num * sizeof(unsigned int), stream);

    dim3 block_md(16, 16);
    dim3 grid_md((width + block_md.x - 1) / block_md.x,
        (height + block_md.y - 1) / block_md.y,
        result_num);

    mean_depth_and_valid_ratio_accumulate_kernel << <grid_md, block_md, 0, stream >> > (
        result_mask_gpu, depth_image_gpu, boxes_gpu, result_num,
        width, height, max_depth, d_stats_sum_gpu, d_stats_valid_cnt_gpu, d_stats_total_cnt_gpu);

    dim3 block_fin(256);
    dim3 grid_fin((result_num + block_fin.x - 1) / block_fin.x);

    finalize_depth_stats_kernel << <grid_fin, block_fin, 0, stream >> > (
        d_stats_sum_gpu, d_stats_valid_cnt_gpu, d_stats_total_cnt_gpu, result_num,
        result_mask_mean_depth_gpu, stem_depth_valid_ratio_gpu);

    // ===== 3) 细化 =====
    dim3 block_thin(16, 16);
    dim3 grid_thin((width + block_thin.x - 1) / block_thin.x,
        (height + block_thin.y - 1) / block_thin.y,
        result_num);

    size_t total_bytes = (size_t)result_num * width * height * sizeof(uint8_t);
    cudaMemcpyAsync(mask_thin_gpu, mask_dilate_gpu, total_bytes, cudaMemcpyDeviceToDevice, stream);

    int max_iterations = 30, consecutive_no_change = 0;
    for (int it = 0; it < max_iterations; ++it) {
        int zero = 0;
        cudaMemcpyToSymbolAsync(d_thin_change_flag, &zero, sizeof(int), 0, cudaMemcpyHostToDevice, stream);

        thinningMarkKernel_optimized << <grid_thin, block_thin, 0, stream >> > (
            mask_thin_gpu, del_mask_gpu, boxes_gpu, width, height, result_num, 0);
        thinningApplyKernel_optimized << <grid_thin, block_thin, 0, stream >> > (
            mask_thin_gpu, del_mask_gpu, width, height, result_num);

        thinningMarkKernel_optimized << <grid_thin, block_thin, 0, stream >> > (
            mask_thin_gpu, del_mask_gpu, boxes_gpu, width, height, result_num, 1);
        thinningApplyKernel_optimized << <grid_thin, block_thin, 0, stream >> > (
            mask_thin_gpu, del_mask_gpu, width, height, result_num);

        cudaStreamSynchronize(stream);
        int changes = 0;
        cudaMemcpyFromSymbol(&changes, d_thin_change_flag, sizeof(int), 0, cudaMemcpyDeviceToHost);
        if (!changes) {
            if (++consecutive_no_change >= 2) break;
        }
        else {
            consecutive_no_change = 0;
        }
    }

    // ===== 4) 候选点搜集 + 选点/最高点/辅助点 =====
    const int kMaxCandidates = 1024;
    Point* candidate_points_gpu = nullptr;
    int* candidate_count_gpu = nullptr;
    cudaMalloc(&candidate_points_gpu, (size_t)result_num * kMaxCandidates * sizeof(Point));
    cudaMalloc(&candidate_count_gpu, (size_t)result_num * sizeof(int));
    cudaMemsetAsync(candidate_count_gpu, 0, (size_t)result_num * sizeof(int), stream);

    dim3 block_c(16, 16);
    dim3 grid_c((width + block_c.x - 1) / block_c.x,
        (height + block_c.y - 1) / block_c.y,
        result_num);

    findCandidatePointsKernel << <grid_c, block_c, 0, stream >> > (
        mask_thin_gpu, boxes_gpu, result_num, width, height,
        candidate_points_gpu, candidate_count_gpu, kMaxCandidates);

    dim3 block_sel(256);
    dim3 grid_sel((result_num + block_sel.x - 1) / block_sel.x);
    selectOptimalPickingPointKernel << <grid_sel, block_sel, 0, stream >> > (
        candidate_points_gpu, candidate_count_gpu, result_num, kMaxCandidates,
        pick_point_gpu, stem_state_gpu, highest_point_gpu, auxiliary_points_gpu);

    cudaFree(candidate_points_gpu);
    cudaFree(candidate_count_gpu);

    // ===== 5) 选点后立即读取采摘点深度 =====
    pick_point_depth_kernel << <grid_fin, block_fin, 0, stream >> > (
        pick_point_gpu, stem_state_gpu, depth_image_gpu, result_num, width, height, pick_point_depth_gpu);

    // ===== 6) 采摘点上下邻近骨架点 =====
    cudaMemsetAsync(up_point_gpu, 0xFF, result_num * sizeof(Point), stream);
    cudaMemsetAsync(down_point_gpu, 0xFF, result_num * sizeof(Point), stream);

    dim3 block_search(256);
    dim3 grid_search((result_num + block_search.x - 1) / block_search.x);
    find_nearby_skeleton_points_kernel << <grid_search, block_search, 0, stream >> > (
        mask_thin_gpu, boxes_gpu, pick_point_gpu, highest_point_gpu, stem_state_gpu,
        result_num, width, height, kSearchDistance, up_point_gpu, down_point_gpu);

    // ===== 7) 基于采摘点自适应半径，骨架二次椭圆膨胀 =====
    int* half_k_gpu = nullptr;
    cudaMalloc(&half_k_gpu, (size_t)result_num * sizeof(int));
    cudaMemsetAsync(half_k_gpu, 0, (size_t)result_num * sizeof(int), stream);

    compute_span_from_pick_kernel << <grid_fin, block_fin, 0, stream >> > (
        mask_dilate_gpu, boxes_gpu, pick_point_gpu, stem_state_gpu,
        result_num, width, height, half_k_gpu);

    cudaMemsetAsync(mask_second_dilate_gpu, 0, total_bytes, stream);

    dim3 block_d2(16, 16);
    dim3 grid_d2((width + block_d2.x - 1) / block_d2.x,
        (height + block_d2.y - 1) / block_d2.y,
        result_num);
    dilate_skeleton_per_mask_kernel << <grid_d2, block_d2, 0, stream >> > (
        mask_thin_gpu, mask_second_dilate_gpu, boxes_gpu, half_k_gpu,
        result_num, width, height);

    cudaFree(half_k_gpu);

    // ===== 8) 二次膨胀完成后，计算5x5局部的二膨胀均深度 =====
    second_dilate_local_median_kernel << <grid_fin, block_fin, 0, stream >> > (
        mask_second_dilate_gpu, depth_image_gpu, pick_point_gpu, stem_state_gpu,
        result_mask_mean_depth_gpu, result_num, width, height,
        second_dilate_mask_median_depth_gpu);

    // ===== 9) 计算骨架左右端点 =====
    if (compute_leftright_points) 
    {
        // 初始化为无效点
        cudaMemsetAsync(left_point_gpu, 0xFF, result_num * sizeof(Point), stream);
        cudaMemsetAsync(right_point_gpu, 0xFF, result_num * sizeof(Point), stream);

        // 启动kernel计算左右端点
        dim3 block_lr(256);
        dim3 grid_lr((result_num + block_lr.x - 1) / block_lr.x);

        find_left_right_points_kernel << <grid_lr, block_lr, 0, stream >> > (
            mask_thin_gpu, boxes_gpu, stem_state_gpu, result_num,
            width, height, left_point_gpu, right_point_gpu);
    }

    // ===== 10) 可视化叠加 =====
    dim3 block_draw(16, 16);
    dim3 grid_draw((width + block_draw.x - 1) / block_draw.x,
        (height + block_draw.y - 1) / block_draw.y,
        result_num);

    draw_mask_and_skeleton_kernel_optimized << <grid_draw, block_draw, 0, stream >> > (
        result_mask_gpu, mask_thin_gpu, original_img_gpu,
        width, height, result_num, boxes_gpu, color_gpu, class_ids_gpu, alpha);

}