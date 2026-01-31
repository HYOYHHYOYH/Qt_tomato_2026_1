#include "cuda_postprocess.h"



static struct
{
    Result* boxes = nullptr;        // 储存filter_boxes_kernel后检测框与mask_weight缓冲区
    float4* box_data = nullptr;     // 优化存储的框坐标(xmin,ymin,xmax,ymax)
    int* count = nullptr;           // 检测计数
    int* indexes = nullptr;         // 排序索引
    bool* keep = nullptr;           // 保留标志

    // 按类别分开存储的计数器
    int* stem_count = nullptr;      // stem类别计数
    int* tomato_count = nullptr;    // tomato类别计数
} nms_gpu_buffers;

static cublasHandle_t cublas_handle = nullptr;      //cuBLAS句柄
Mask_weight* nms_mask_weight;       // 储存nms之后的mask weight
float* output_mask;                 // float* mask_weight和segment head矩阵相乘结果 numboxes*32 * 32*160*160 = numboxes * 160 * 160


/*********************************************************************************************************************************/
/*********************************************************************************************************************************/


void cuda_postprocess_init(
    int max_detections,
    int max_anchors_filter,
    int prob_map_channel,
    int prob_map_h,
    int prob_map_w,
    int model_input_h,
    int model_input_w)
{
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.boxes, max_anchors_filter * sizeof(Result)));
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.box_data, max_anchors_filter * sizeof(float4)));
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.count, sizeof(int)));
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.stem_count, sizeof(int)));
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.tomato_count, sizeof(int)));
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.indexes, max_anchors_filter * sizeof(int)));
    CUDA_CHECK(cudaMalloc(&nms_gpu_buffers.keep, max_anchors_filter * sizeof(bool)));
    CUDA_CHECK(cudaMalloc(&nms_mask_weight, max_detections * sizeof(Mask_weight)));
    CUDA_CHECK(cudaMalloc(&output_mask, max_detections * prob_map_h * prob_map_w * sizeof(float)));


    cublasStatus_t status = cublasCreate(&cublas_handle);
    if (status != CUBLAS_STATUS_SUCCESS)
    {
        printf("CUBLAS initialization failed!");
    }
}


/*********************************************************************************************************************************/
/*********************************************************************************************************************************/


void cuda_postprocess_destroy()
{
    CUDA_CHECK(cudaFree(nms_gpu_buffers.boxes));
    CUDA_CHECK(cudaFree(nms_gpu_buffers.box_data));
    CUDA_CHECK(cudaFree(nms_gpu_buffers.count));
    CUDA_CHECK(cudaFree(nms_gpu_buffers.stem_count));
    CUDA_CHECK(cudaFree(nms_gpu_buffers.tomato_count));
    CUDA_CHECK(cudaFree(nms_gpu_buffers.indexes));
    CUDA_CHECK(cudaFree(nms_gpu_buffers.keep));
    nms_gpu_buffers = {};

    if (nms_mask_weight)
    {
        CUDA_CHECK(cudaFree(nms_mask_weight));
        nms_mask_weight = nullptr;
    }
    if (output_mask)
    {
        CUDA_CHECK(cudaFree(output_mask));
        output_mask = nullptr;
    }
    if (cublas_handle)
    {
        cublasDestroy(cublas_handle);
        cublas_handle = nullptr;
    }
}


/*********************************************************************************************************************************/
/*********************************************************************************************************************************/


__global__ void filter_boxes_kernel(
    const float* detecthead_output,
    int num_anchors,
    int max_anchors_filter,
    int num_classes,
    float conf_thres,
    int prob_map_channel,
    Result* boxes,
    float4* box_data,
    int* count)
{
    int position = blockDim.x * blockIdx.x + threadIdx.x;
    int detection_attribute_size = 4 + num_classes + prob_map_channel;

    if (position >= num_anchors)
    {
        return;
    }

    const float* detect_head_data = detecthead_output + position * detection_attribute_size;
    const float center_x = detect_head_data[0];
    const float center_y = detect_head_data[1];
    const float width = detect_head_data[2];
    const float height = detect_head_data[3];

    //寻找最大类别分数
    float max_score = 0;
    int class_index = -1;
#pragma unroll 8 
    for (int i = 0; i < num_classes; i++)
    {
        float score = detect_head_data[i + 4];
        if (score > max_score)
        {
            max_score = score;
            class_index = i;
        }
    }

    //过滤低置信度框
    if (max_score < conf_thres)
    {
        return;
    }

    //原子递增计数器
    const int idx = atomicAdd(count, 1);
    if (idx >= max_anchors_filter)
    {
        return;
    }

    //储存结果
    float xmin = center_x - 0.5f * width;
    float ymin = center_y - 0.5f * height;
    float xmax = center_x + 0.5f * width;
    float ymax = center_y + 0.5f * height;
    boxes[idx].xmin = xmin;
    boxes[idx].ymin = ymin;
    boxes[idx].xmax = xmax;
    boxes[idx].ymax = ymax;
    boxes[idx].conf = max_score;
    boxes[idx].class_id = class_index;

#pragma unroll 4 
    for (int i = 0; i < prob_map_channel; ++i)
    {
        boxes[idx].mask_weight[i] = detect_head_data[i + 4 + num_classes];
    }

    box_data[idx] = make_float4(xmin, ymin, xmax, ymax);
}

/*********************************************************************************************************************************/

__device__ __forceinline__ float box_iou(const float4& a, const float4& b)
{
    float xx1 = fmaxf(a.x, b.x);    // 交集左上角x
    float yy1 = fmaxf(a.y, b.y);    // 交集左上角y
    float xx2 = fminf(a.z, b.z);    // 交集右下角x
    float yy2 = fminf(a.w, b.w);    // 交集右下角y

    // 计算交集面积，如果没有交集则为0
    float w = fmaxf(0.0f, xx2 - xx1);
    float h = fmaxf(0.0f, yy2 - yy1);
    float inter_area = w * h;

    // 计算两个框的面积
    float box1_area = (a.z - a.x) * (a.w - a.y);
    float box2_area = (b.z - b.x) * (b.w - b.y);

    // 计算并集面积 = 两个框面积之和 - 交集面积
    float union_area = box1_area + box2_area - inter_area;

    // 计算IoU
    return (union_area > 0.0f) ? inter_area / union_area : 0.0f;
}

/*********************************************************************************************************************************/

struct compare_conf
{
    const Result* boxes;
    compare_conf(const Result* _boxes) : boxes(_boxes) {}

    __device__ bool operator()(int a, int b) const
    {
        return boxes[a].conf > boxes[b].conf;
    }
};

/*********************************************************************************************************************************/

__global__ void nms_save_kernel_by_class(
    Result* boxes,
    float4* box_data,
    int num_objects,
    float nms_threshold,
    int* final_stem_count,
    int* final_tomato_count,
    int max_detections,
    int prob_map_channel,
    int* indexes,
    Boxes* result_stem_box,
    Boxes* result_tomato_box,
    float* result_stem_conf,
    float* result_tomato_conf,
    int* result_stem_class_id,
    int* result_tomato_class_id,
    Mask_weight* mask_weight,
    const AffineMatrix output_to_input)
{
    int position = blockDim.x * blockIdx.x + threadIdx.x;

    if (position >= num_objects)
    {
        return;
    }

    //获取当前线程处理的框的索引(此处idx按filter_boxes_kernel输出的索引)
    int idx = indexes[position];

    //获取当前线程处理的框的信息
    float4 current_box = box_data[idx];
    int current_class = boxes[idx].class_id;

    bool keep = true;

    //与比当前线程处理的框得分更高的框进行比较（索引排序是按置信度倒序）
    for (int i = 0; i < position; i++)
    {
        int prior_idx = indexes[i];

        //类别不同不进行比较
        if (boxes[prior_idx].class_id != current_class)
        {
            continue;
        }

        //计算IoU
        float iou = box_iou(current_box, box_data[prior_idx]);

        //IoU超过阈值则抑制当前框
        if (iou > nms_threshold)
        {
            keep = false;
            break;
        }
    }

    //储存结果，分别存储不同类别
    if (keep)
    {
        //box位置信息[映射至原图]
        float xmin = current_box.x;
        float ymin = current_box.y;
        float xmax = current_box.z;
        float ymax = current_box.w;
        //获取仿射变换矩阵的参数
        float m_x1 = output_to_input.value[0];
        float m_y1 = output_to_input.value[1];
        float m_z1 = output_to_input.value[2];
        float m_x2 = output_to_input.value[3];
        float m_y2 = output_to_input.value[4];
        float m_z2 = output_to_input.value[5];
        //原图位置
        float xmin_trans = m_x1 * xmin + m_y1 * ymin + m_z1;
        float ymin_trans = m_x2 * xmin + m_y2 * ymin + m_z2;
        float xmax_trans = m_x1 * xmax + m_y1 * ymax + m_z1;
        float ymax_trans = m_x2 * xmax + m_y2 * ymax + m_z2;

        // 根据类别分别存储到对应的结果数组中
        if (current_class == 0) // stem 类别
        {
            int out_idx = atomicAdd(final_stem_count, 1);
            if (out_idx >= max_detections)
            {
                return;
            }

            //box位置
            result_stem_box[out_idx].box = make_float4(xmin_trans, ymin_trans, xmax_trans, ymax_trans);
            //box分数
            result_stem_conf[out_idx] = boxes[idx].conf;
            //box类别id
            result_stem_class_id[out_idx] = boxes[idx].class_id;
            //mask权重（仅为stem类别保存mask权重）
            memcpy(&mask_weight[out_idx].data, boxes[idx].mask_weight, sizeof(float) * prob_map_channel);
        }
        else if (current_class == 1) // tomato 类别
        {
            int out_idx = atomicAdd(final_tomato_count, 1);
            if (out_idx >= max_detections)
            {
                return;
            }

            //box位置
            result_tomato_box[out_idx].box = make_float4(xmin_trans, ymin_trans, xmax_trans, ymax_trans);
            //box分数
            result_tomato_conf[out_idx] = boxes[idx].conf;
            //box类别id
            result_tomato_class_id[out_idx] = boxes[idx].class_id;
        }
    }
}

/*********************************************************************************************************************************/

void cuda_nms_by_class(
    float* detecthead_output_buffer,
    int num_anchors,
    int max_anchors_filter,
    int num_classes,
    float conf_thres,
    float nms_thres,
    int max_detections,
    int prob_map_channel,
    int& result_stem_num,
    int& result_tomato_num,
    Boxes* result_stem_box,
    Boxes* result_tomato_box,
    float* result_stem_conf,
    float* result_tomato_conf,
    int* result_stem_class_id,
    int* result_tomato_class_id,
    const AffineMatrix output_to_input,
    cudaStream_t stream)
{
    //重置计数器和保留标志
    CUDA_CHECK(cudaMemsetAsync(nms_gpu_buffers.count, 0, sizeof(int), stream));
    CUDA_CHECK(cudaMemsetAsync(nms_gpu_buffers.stem_count, 0, sizeof(int), stream));
    CUDA_CHECK(cudaMemsetAsync(nms_gpu_buffers.tomato_count, 0, sizeof(int), stream));
    CUDA_CHECK(cudaMemsetAsync(nms_gpu_buffers.keep, true, max_anchors_filter * sizeof(bool), stream));

    //1、过滤低置信度检测框
    const int threads_filter = 512;
    int blocks_filter = (num_anchors + threads_filter - 1) / threads_filter;
    filter_boxes_kernel << <blocks_filter, threads_filter, 0, stream >> > (
        detecthead_output_buffer,
        num_anchors,
        max_anchors_filter,
        num_classes,
        conf_thres,
        prob_map_channel,
        nms_gpu_buffers.boxes,
        nms_gpu_buffers.box_data,
        nms_gpu_buffers.count);

    //2、获取过滤低置信度框之后检测框数量
    int num_detections = 0;
    CUDA_CHECK(cudaMemcpyAsync(&num_detections, nms_gpu_buffers.count, sizeof(int), cudaMemcpyDeviceToHost, stream));

    if (num_detections == 0)
    {
        result_stem_num = 0;
        result_tomato_num = 0;
        return;
    }

    //3、生成索引数组[0, 1, 2, ..., num_detections-1]
    thrust::sequence(thrust::cuda::par.on(stream),          //在GPU上执行并且绑定cuda流实现异步执行
        nms_gpu_buffers.indexes,                            //序列起始位置（GPU指针）
        nms_gpu_buffers.indexes + num_detections);          //序列结束位置（GPU指针）

    //4、按置信度降序排序   重排索引数组 nms_gpu_buffers.boxes内存布局核顺序完全不变
    thrust::sort(
        thrust::cuda::par.on(stream),                       //执行策略：在指定CUDA流上异步执行
        nms_gpu_buffers.indexes,                            //待排序的索引数组起始地址（GPU内存）
        nms_gpu_buffers.indexes + num_detections,           //结束地址
        compare_conf(nms_gpu_buffers.boxes));                 //自定义比较器（按boxes的置信度降序）

    //5、NMS与结果存储 - 按类别分开存储
    const int threads_nms = 512;
    int blocks_nms = (num_detections + threads_nms - 1) / threads_nms;
    nms_save_kernel_by_class << <blocks_nms, threads_nms, 0, stream >> > (
        nms_gpu_buffers.boxes,
        nms_gpu_buffers.box_data,
        num_detections,
        nms_thres,
        nms_gpu_buffers.stem_count,
        nms_gpu_buffers.tomato_count,
        max_detections,
        prob_map_channel,
        nms_gpu_buffers.indexes,
        result_stem_box,
        result_tomato_box,
        result_stem_conf,
        result_tomato_conf,
        result_stem_class_id,
        result_tomato_class_id,
        nms_mask_weight,
        output_to_input);

    // 获取各类别检测结果数量
    CUDA_CHECK(cudaMemcpyAsync(&result_stem_num, nms_gpu_buffers.stem_count, sizeof(int), cudaMemcpyDeviceToHost, stream));
    CUDA_CHECK(cudaMemcpyAsync(&result_tomato_num, nms_gpu_buffers.tomato_count, sizeof(int), cudaMemcpyDeviceToHost, stream));

    ////此处额外增加的，考虑是否删除
    //CUDA_CHECK(cudaStreamSynchronize(stream));
}


/*********************************************************************************************************************************/
/*********************************************************************************************************************************/


void computeMasksWithCublas(
    int prob_map_channel,
    int prob_map_h,
    int prob_map_w,
    const Mask_weight* mask_weight_buffer,
    const float* prob_map,
    float* output_mask_buffer,
    int numBoxes,
    cudaStream_t stream)
{
    const int mask_pixels = prob_map_h * prob_map_w;

    cublasSetStream(cublas_handle, stream);

    // C = alpha*A*B + beta*C
    const float alpha = 1.0f;
    const float beta = 0.0f;


    //矩阵A：prob_map        矩阵B：mask_weight
    //cublas中矩阵是列优先，实际计算的是(B^T * A^T)^T
    cublasStatus_t cublasStatus = cublasSgemm(
        cublas_handle,
        CUBLAS_OP_N,           // 不转置B
        CUBLAS_OP_N,           // 不转置A
        mask_pixels,           // m: 输出矩阵C的行数（注意CUBLAS是列主序，m是最终C的行数）
        numBoxes,              // n: C的列数
        prob_map_channel,      // k: A的列数/B的行数
        &alpha,                // 缩放因子alpha
        prob_map,              // A矩阵
        mask_pixels,           // A的leading dimension
        &(mask_weight_buffer[0].data[0]),    // B矩阵
        prob_map_channel,      // B的leading dimension
        &beta,                 // 缩放因子beta
        output_mask_buffer,    // C矩阵
        mask_pixels);          // C的leading dimension


    if (cublasStatus != CUBLAS_STATUS_SUCCESS)
    {
        printf("mask计算失败: %d\n", cublasStatus);
    }
}

/*********************************************************************************************************************************/

__global__ void resize_crop_binarize_mask_kernel(
    float* input_mask,
    uint8_t* output_mask,
    int prob_map_w,
    int prob_map_h,
    int input_w,
    int input_h,
    AffineMatrix i2p,
    Boxes* boxes,
    int num_masks,
    int* class_ids)
{
    int mask_idx = blockIdx.z;
    int dx = blockIdx.x * blockDim.x + threadIdx.x;
    int dy = blockIdx.y * blockDim.y + threadIdx.y;

    if (dx >= input_w || dy >= input_h || mask_idx >= num_masks)
    {
        return;
    }

    const int mask_offset = mask_idx * prob_map_h * prob_map_w;
    const int output_offset = mask_idx * input_h * input_w + dy * input_w + dx;

    // 获取当前box的坐标
    float4 box = boxes[mask_idx].box;
    bool inside = (dx >= box.x) && (dx <= box.z) && (dy >= box.y) && (dy <= box.w);

    if (!inside)
    {
        output_mask[output_offset] = 0;
        return;
    }

    // 坐标变换: input -> prob_map
    float x = i2p.value[0] * dx + i2p.value[1] * dy + i2p.value[2];
    float y = i2p.value[3] * dx + i2p.value[4] * dy + i2p.value[5];

    //偏移量[重要]
    x -= 0.5f;
    y -= 0.5f;


    // 边界检查
    if (x < 0 || y < 0 || x >= prob_map_w || y >= prob_map_h)
    {
        output_mask[output_offset] = 0;
        return;
    }

    // 双线性插值
    int x_low = __float2int_rd(x);
    int y_low = __float2int_rd(y);
    int x_high = min(x_low + 1, prob_map_w - 1);
    int y_high = min(y_low + 1, prob_map_h - 1);

    float u = x - x_low;
    float v = y - y_low;

    // 读取四个邻近点的值
    float v1 = input_mask[mask_offset + y_low * prob_map_w + x_low];
    float v2 = input_mask[mask_offset + y_low * prob_map_w + x_high];
    float v3 = input_mask[mask_offset + y_high * prob_map_w + x_low];
    float v4 = input_mask[mask_offset + y_high * prob_map_w + x_high];

    // 插值计算
    float value = (1 - u) * (1 - v) * v1 + u * (1 - v) * v2 + (1 - u) * v * v3 + u * v * v4;

    // 二值化并转换为uint8_t
    bool show = value > 0.0f;
    output_mask[output_offset] = show ? 255 : 0;
}

/*********************************************************************************************************************************/

void cuda_process_stem_mask(
    float* prob_map_buffer,
    int prob_map_channel,
    int prob_map_h,
    int prob_map_w,
    int original_image_h,
    int original_image_w,
    int model_input_h,
    int model_input_w,
    AffineMatrix output_to_input,
    AffineMatrix input_2_prob,
    int stem_num_detections,
    Boxes* stem_boxes,
    uint8_t* stem_mask_gpu,
    int* stem_class_id,
    cudaStream_t stream)
{
    if (stem_num_detections == 0)
    {
        return;
    }

    //1、mask_weight 与 prob_map 矩阵相乘
    computeMasksWithCublas(
        prob_map_channel,
        prob_map_h,
        prob_map_w,
        nms_mask_weight,
        prob_map_buffer,
        output_mask,
        stem_num_detections,
        stream);

    //2、mask resize为original image size(双线性插值)、裁剪mask(保留框内mask，框外mask置为零)、二值化(阈值为0)
    dim3 block_resize(16, 16);
    dim3 grid_resize(
        (original_image_w + block_resize.x - 1) / block_resize.x,
        (original_image_h + block_resize.y - 1) / block_resize.y,
        stem_num_detections);
    resize_crop_binarize_mask_kernel << <grid_resize, block_resize, 0, stream >> > (
        output_mask,
        stem_mask_gpu,
        prob_map_w,
        prob_map_h,
        original_image_w,
        original_image_h,
        input_2_prob,
        stem_boxes,
        stem_num_detections,
        stem_class_id);
}


/*********************************************************************************************************************************/
/*********************************************************************************************************************************/

void cuda_postprocess(
    float* infer_detecthead_output_buffer,
    float* infer_maskhead_output_buffer,
    int num_anchors,
    int max_anchors_filter,
    int num_classes,
    float conf_thres,
    float nms_thres,
    int max_detections,
    int prob_map_channel,
    int prob_map_h,
    int prob_map_w,
    int model_input_h,
    int model_input_w,
    int original_img_h,
    int original_img_w,
    AffineMatrix output_to_input,
    AffineMatrix input_to_prob,
    int& result_stem_num,
    int& result_tomato_num,
    Boxes* result_stem_box,
    Boxes* result_tomato_box,
    float* result_stem_conf,
    float* result_tomato_conf,
    int* result_stem_class_id,
    int* result_tomato_class_id,
    uint8_t* result_stem_mask,
    cudaStream_t stream)
{
    //按类别分开进行NMS
    cuda_nms_by_class(
        infer_detecthead_output_buffer,
        num_anchors,
        max_anchors_filter,
        num_classes,
        conf_thres,
        nms_thres,
        max_detections,
        prob_map_channel,
        result_stem_num,
        result_tomato_num,
        result_stem_box,
        result_tomato_box,
        result_stem_conf,
        result_tomato_conf,
        result_stem_class_id,
        result_tomato_class_id,
        output_to_input,
        stream);

    //仅处理stem的mask
    cuda_process_stem_mask(
        infer_maskhead_output_buffer,
        prob_map_channel,
        prob_map_h,
        prob_map_w,
        original_img_h,
        original_img_w,
        model_input_h,
        model_input_w,
        output_to_input,
        input_to_prob,
        result_stem_num,
        result_stem_box,
        result_stem_mask,
        result_stem_class_id,
        stream);
}


