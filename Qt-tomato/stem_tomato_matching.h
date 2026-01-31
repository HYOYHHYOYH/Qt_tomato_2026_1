#pragma once
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include "cuda_postprocess.h"


struct MatchParams
{
    float BIG_M = 1e6f;
    float min_contain = 0.6f;
    float min_iou = 0.0f;
    float max_dx_w = 1.6f;
    float max_dy_h = 2.0f;
    float size_min = 0.01f;
    float size_max = 0.6f;
    float w_dist = 1.0f;
    float w_iou = 0.5f;
    float w_band = 0.6f;
    float w_dx = 0.2f;
    float w_dy = 0.2f;
    float band_ratio = 0.4f;
    float secondary_overlap_threshold = 0.7f;
};

class StemTomatoMatcher
{
public:
    StemTomatoMatcher(const MatchParams& params = MatchParams());
    ~StemTomatoMatcher();

    // 主匹配函数
    void match(
        const Boxes* stem_boxes,
        const Boxes* tomato_boxes,
        int num_stems,
        int num_tomatoes,
        int* stem_match_state,        // 输出: 0=未匹配, 1=匹配成功
        int* tomato_match_state,      // 输出: 0=未匹配, 1=匹配成功
        int* stem_match_tomato_index  // 输出: stem对应的tomato索引 (-1=未匹配)
    );

private:
    MatchParams params_;

    // 几何计算函数
    float area(const Boxes& box) const;
    float iou(const Boxes& boxA, const Boxes& boxB) const;
    void center(const Boxes& box, float& cx, float& cy) const;
    float containment_ratio(const Boxes& outer, const Boxes& inner) const;
    float top_band_ratio(const Boxes& tomato, float stem_center_y) const;
    float overlap_ratio_on_stem(const Boxes& stem, const Boxes& tomato) const;

    // 代价矩阵构建
    void build_cost_matrix(
        const Boxes* tomatoes,
        const Boxes* stems,
        int num_stems,
        int num_tomatoes,
        std::vector<std::vector<float>>& cost_matrix
    );

    // 匈牙利算法
    void hungarian_algorithm(
        const std::vector<std::vector<float>>& cost_matrix,
        std::vector<int>& stem_to_tomato,
        std::vector<int>& tomato_to_stem
    );

    // 二次匹配
    void secondary_matching(
        const Boxes* stems,
        const Boxes* tomatoes,
        int num_stems,
        int num_tomatoes,
        std::vector<bool>& used_stems,
        std::vector<bool>& used_tomatoes,
        std::vector<int>& stem_to_tomato  // 新增：记录匹配关系
    );

    // 匈牙利算法辅助函数
    bool dfs(int u, const std::vector<std::vector<float>>& cost_matrix,
        std::vector<int>& match_x, std::vector<int>& match_y,
        std::vector<float>& lx, std::vector<float>& ly,
        std::vector<bool>& vis_x, std::vector<bool>& vis_y,
        std::vector<float>& slack, float& delta);
};