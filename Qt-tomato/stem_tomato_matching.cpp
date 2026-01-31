#include "stem_tomato_matching.h"
#include <iostream>
#include <queue>

StemTomatoMatcher::StemTomatoMatcher(const MatchParams& params)
    : params_(params)
{
}

StemTomatoMatcher::~StemTomatoMatcher()
{
}

float StemTomatoMatcher::area(const Boxes& box) const
{
    float w = std::max(0.0f, box.box.z - box.box.x);
    float h = std::max(0.0f, box.box.w - box.box.y);
    return w * h;
}

float StemTomatoMatcher::iou(const Boxes& boxA, const Boxes& boxB) const
{
    float x1 = std::max(boxA.box.x, boxB.box.x);
    float y1 = std::max(boxA.box.y, boxB.box.y);
    float x2 = std::min(boxA.box.z, boxB.box.z);
    float y2 = std::min(boxA.box.w, boxB.box.w);

    float inter = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
    if (inter <= 0.0f)
        return 0.0f;

    float aA = area(boxA);
    float aB = area(boxB);
    return inter / std::max(1e-6f, aA + aB - inter);
}

void StemTomatoMatcher::center(const Boxes& box, float& cx, float& cy) const
{
    cx = (box.box.x + box.box.z) / 2.0f;
    cy = (box.box.y + box.box.w) / 2.0f;
}

float StemTomatoMatcher::containment_ratio(const Boxes& outer, const Boxes& inner) const
{
    float x1 = std::max(outer.box.x, inner.box.x);
    float y1 = std::max(outer.box.y, inner.box.y);
    float x2 = std::min(outer.box.z, inner.box.z);
    float y2 = std::min(outer.box.w, inner.box.w);

    float inter = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
    float a_in = area(inner);
    if (a_in <= 0.0f)
        return 0.0f;
    return inter / a_in;
}

float StemTomatoMatcher::top_band_ratio(const Boxes& tomato, float stem_center_y) const
{
    float y1 = tomato.box.y;
    float y2 = tomato.box.w;
    float h = std::max(1e-6f, y2 - y1);
    float top_band_end = y1 + params_.band_ratio * h;

    if (stem_center_y >= top_band_end)
        return 0.0f;
    return (top_band_end - stem_center_y) / std::max(1e-6f, top_band_end - y1);
}

float StemTomatoMatcher::overlap_ratio_on_stem(const Boxes& stem, const Boxes& tomato) const
{
    float x1 = std::max(stem.box.x, tomato.box.x);
    float y1 = std::max(stem.box.y, tomato.box.y);
    float x2 = std::min(stem.box.z, tomato.box.z);
    float y2 = std::min(stem.box.w, tomato.box.w);

    float inter = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
    float stem_area = area(stem);
    if (stem_area <= 0.0f)
        return 0.0f;
    return inter / stem_area;
}

void StemTomatoMatcher::build_cost_matrix(
    const Boxes* tomatoes,
    const Boxes* stems,
    int num_stems,
    int num_tomatoes,
    std::vector<std::vector<float>>& cost_matrix)
{
    cost_matrix.assign(num_stems, std::vector<float>(num_tomatoes, params_.BIG_M));

    for (int i = 0; i < num_stems; ++i)
    {
        float sx, sy;
        center(stems[i], sx, sy);
        float s_area = area(stems[i]);

        for (int j = 0; j < num_tomatoes; ++j)
        {
            float tx, ty;
            center(tomatoes[j], tx, ty);
            float t_area = area(tomatoes[j]);

            float w = std::max(1e-6f, tomatoes[j].box.z - tomatoes[j].box.x);
            float h = std::max(1e-6f, tomatoes[j].box.w - tomatoes[j].box.y);
            float diag = std::sqrt(w * w + h * h);

            // 硬性约束
            if (sy >= ty) continue;  // stem必须在tomato上方

            float dx = std::abs(sx - tx);
            float dy = ty - sy;
            if (dx > params_.max_dx_w * w || dy > params_.max_dy_h * h)
                continue;

            float contain = containment_ratio(tomatoes[j], stems[i]);
            if (contain < params_.min_contain)
                continue;

            if (t_area <= 0.0f)
                continue;

            float ratio = s_area / t_area;
            if (ratio < params_.size_min || ratio > params_.size_max)
                continue;

            float iou_val = iou(tomatoes[j], stems[i]);
            if (iou_val < params_.min_iou)
                continue;

            // 软性代价
            float dist_norm = std::sqrt((sx - tx) * (sx - tx) + (sy - ty) * (sy - ty)) / (diag + 1e-6f);
            float iou_pen = 1.0f - iou_val;
            float band = top_band_ratio(tomatoes[j], sy);
            float band_bonus = -params_.w_band * band;
            float dx_norm = dx / (w + 1e-6f);
            float dy_norm = dy / (h + 1e-6f);
            float dy_over = std::max(0.0f, dy_norm - 1.0f);

            float cost = params_.w_dist * dist_norm +
                params_.w_iou * iou_pen +
                params_.w_dx * dx_norm +
                params_.w_dy * dy_over +
                band_bonus;

            cost_matrix[i][j] = std::max(0.0f, cost);
        }
    }
}

bool StemTomatoMatcher::dfs(
    int u,
    const std::vector<std::vector<float>>& cost_matrix,
    std::vector<int>& match_x,
    std::vector<int>& match_y,
    std::vector<float>& lx,
    std::vector<float>& ly,
    std::vector<bool>& vis_x,
    std::vector<bool>& vis_y,
    std::vector<float>& slack,
    float& delta)
{
    vis_x[u] = true;
    int n = cost_matrix[u].size();

    for (int v = 0; v < n; ++v)
    {
        if (vis_y[v]) continue;

        float tmp = lx[u] + ly[v] - cost_matrix[u][v];

        if (std::abs(tmp) < 1e-6f)  // 相等子图中的边
        {
            vis_y[v] = true;
            if (match_y[v] == -1 || dfs(match_y[v], cost_matrix, match_x, match_y, lx, ly, vis_x, vis_y, slack, delta))
            {
                match_x[u] = v;
                match_y[v] = u;
                return true;
            }
        }
        else
        {
            slack[v] = std::min(slack[v], tmp);
        }
    }
    return false;
}

void StemTomatoMatcher::hungarian_algorithm(
    const std::vector<std::vector<float>>& cost_matrix,
    std::vector<int>& stem_to_tomato,
    std::vector<int>& tomato_to_stem)
{
    int n_stems = cost_matrix.size();
    int n_tomatoes = n_stems > 0 ? cost_matrix[0].size() : 0;

    if (n_stems == 0 || n_tomatoes == 0)
        return;

    // 转换为最大权匹配（取负）
    float max_val = 0.0f;
    for (int i = 0; i < n_stems; ++i)
    {
        for (int j = 0; j < n_tomatoes; ++j)
        {
            if (cost_matrix[i][j] < params_.BIG_M * 0.1f)
            {
                max_val = std::max(max_val, cost_matrix[i][j]);
            }
        }
    }

    std::vector<std::vector<float>> weight_matrix(n_stems, std::vector<float>(n_tomatoes));
    for (int i = 0; i < n_stems; ++i)
    {
        for (int j = 0; j < n_tomatoes; ++j)
        {
            if (cost_matrix[i][j] < params_.BIG_M * 0.1f)
            {
                weight_matrix[i][j] = max_val - cost_matrix[i][j];
            }
            else
            {
                weight_matrix[i][j] = 0.0f;
            }
        }
    }

    stem_to_tomato.assign(n_stems, -1);
    tomato_to_stem.assign(n_tomatoes, -1);

    std::vector<float> lx(n_stems, 0.0f);
    std::vector<float> ly(n_tomatoes, 0.0f);

    // 初始化顶标
    for (int i = 0; i < n_stems; ++i)
    {
        lx[i] = *std::max_element(weight_matrix[i].begin(), weight_matrix[i].end());
    }

    // KM算法主循环
    for (int u = 0; u < n_stems; ++u)
    {
        std::vector<float> slack(n_tomatoes, std::numeric_limits<float>::max());

        while (true)
        {
            std::vector<bool> vis_x(n_stems, false);
            std::vector<bool> vis_y(n_tomatoes, false);
            float delta = 0.0f;

            if (dfs(u, weight_matrix, stem_to_tomato, tomato_to_stem, lx, ly, vis_x, vis_y, slack, delta))
            {
                break;
            }

            // 更新顶标
            float d = std::numeric_limits<float>::max();
            for (int v = 0; v < n_tomatoes; ++v)
            {
                if (!vis_y[v])
                {
                    d = std::min(d, slack[v]);
                }
            }

            if (d == std::numeric_limits<float>::max())
                break;

            for (int i = 0; i < n_stems; ++i)
            {
                if (vis_x[i]) lx[i] -= d;
            }
            for (int j = 0; j < n_tomatoes; ++j)
            {
                if (vis_y[j])
                {
                    ly[j] += d;
                }
                else
                {
                    slack[j] -= d;
                }
            }
        }
    }

    // 过滤无效匹配
    for (int i = 0; i < n_stems; ++i)
    {
        int j = stem_to_tomato[i];
        if (j != -1 && cost_matrix[i][j] >= params_.BIG_M * 0.1f)
        {
            stem_to_tomato[i] = -1;
            tomato_to_stem[j] = -1;
        }
    }
}

void StemTomatoMatcher::secondary_matching(
    const Boxes* stems,
    const Boxes* tomatoes,
    int num_stems,
    int num_tomatoes,
    std::vector<bool>& used_stems,
    std::vector<bool>& used_tomatoes,
    std::vector<int>& stem_to_tomato)
{
    struct Candidate
    {
        float overlap;
        int stem_idx;
        int tomato_idx;

        bool operator<(const Candidate& other) const
        {
            return overlap > other.overlap;  // 降序
        }
    };

    std::vector<Candidate> candidates;

    for (int i = 0; i < num_stems; ++i)
    {
        if (used_stems[i]) continue;

        for (int j = 0; j < num_tomatoes; ++j)
        {
            if (used_tomatoes[j]) continue;

            float overlap = overlap_ratio_on_stem(stems[i], tomatoes[j]);
            if (overlap >= params_.secondary_overlap_threshold)
            {
                candidates.push_back({ overlap, i, j });
            }
        }
    }

    std::sort(candidates.begin(), candidates.end());

    for (const auto& cand : candidates)
    {
        if (!used_stems[cand.stem_idx] && !used_tomatoes[cand.tomato_idx])
        {
            used_stems[cand.stem_idx] = true;
            used_tomatoes[cand.tomato_idx] = true;
            stem_to_tomato[cand.stem_idx] = cand.tomato_idx;  // 记录匹配关系
        }
    }
}

void StemTomatoMatcher::match(
    const Boxes* stem_boxes,
    const Boxes* tomato_boxes,
    int num_stems,
    int num_tomatoes,
    int* stem_match_state,
    int* tomato_match_state,
    int* stem_match_tomato_index)
{
    // 初始化状态为未匹配
    for (int i = 0; i < num_stems; ++i)
    {
        stem_match_state[i] = 0;
        stem_match_tomato_index[i] = -1;  // 初始化匹配索引为-1
    }
    for (int j = 0; j < num_tomatoes; ++j)
        tomato_match_state[j] = 0;

    if (num_stems == 0 || num_tomatoes == 0)
        return;

    // 第一次匹配：匈牙利算法
    std::vector<std::vector<float>> cost_matrix;
    build_cost_matrix(tomato_boxes, stem_boxes, num_stems, num_tomatoes, cost_matrix);

    std::vector<int> stem_to_tomato, tomato_to_stem;
    hungarian_algorithm(cost_matrix, stem_to_tomato, tomato_to_stem);

    std::vector<bool> used_stems(num_stems, false);
    std::vector<bool> used_tomatoes(num_tomatoes, false);

    for (int i = 0; i < num_stems; ++i)
    {
        if (stem_to_tomato[i] != -1)
        {
            stem_match_state[i] = 1;
            tomato_match_state[stem_to_tomato[i]] = 1;
            stem_match_tomato_index[i] = stem_to_tomato[i];  // 记录匹配的tomato索引
            used_stems[i] = true;
            used_tomatoes[stem_to_tomato[i]] = true;
        }
    }

    // 第二次匹配：基于重叠比例
    secondary_matching(stem_boxes, tomato_boxes, num_stems, num_tomatoes,
        used_stems, used_tomatoes, stem_to_tomato);

    for (int i = 0; i < num_stems; ++i)
    {
        if (used_stems[i])
        {
            stem_match_state[i] = 1;
            if (stem_match_tomato_index[i] == -1)  // 如果是二次匹配成功的
            {
                stem_match_tomato_index[i] = stem_to_tomato[i];
            }
        }
    }
    for (int j = 0; j < num_tomatoes; ++j)
    {
        if (used_tomatoes[j])
            tomato_match_state[j] = 1;
    }
}