#ifndef _ARC_FACE_H_
#define _ARC_FACE_H_

#include "rknn_api.h"

/* ArcFace (InsightFace w600k_mbf / MobileFaceNet) RKNN 推理上下文
 * 模型: ArcFace_w600k_mbf.rknn (rknn-toolkit2 2.5.0, RK3588)
 * 输入: 112x112 RGB uint8 (HWC)，模型内部已含 (x-127.5)/127.5 归一化
 * 输出: 512 维人脸特征向量（推理后做 L2 归一化）
 */
typedef struct {
    rknn_context rknn_ctx;
    rknn_input_output_num io_num;
    rknn_tensor_attr *input_attrs;
    rknn_tensor_attr *output_attrs;
    int model_channel;
    int model_width;
    int model_height;
    int emb_dim;
} arcface_context_t;

int init_arcface_model(const char *model_path, arcface_context_t *app_ctx);

int release_arcface_model(arcface_context_t *app_ctx);

/* rgb: model_width * model_height * 3 的 uint8 RGB 连续内存（112x112）
 * out_emb / out_emb_cap: 输出的 L2 归一化特征向量（512 维 float）
 * 返回: 成功时返回特征维度 (>0)，失败返回 -1
 */
int inference_arcface_model(arcface_context_t *app_ctx, const unsigned char *rgb,
                            float *out_emb, int out_emb_cap);

#endif  // _ARC_FACE_H_
