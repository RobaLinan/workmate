#ifndef _FACE_ALIGN_H_
#define _FACE_ALIGN_H_

#include <vector>
#include <opencv2/opencv.hpp>
#include "retinaface.h"

/* 5 点相似变换（最小二乘，不镜像：仅缩放+旋转+平移）
 * src / dst: 5 对对应点；返回 2x3 CV_64F 仿射矩阵（src -> dst）
 */
cv::Mat similarity_transform_ls(const std::vector<cv::Point2f> &src,
                                const std::vector<cv::Point2f> &dst);

/* 用 RetinaFace 的 5 个关键点把人脸对齐裁成 ArcFace 标准图（默认 112x112）
 * pts 顺序: [眼, 眼, 鼻尖, 嘴角, 嘴角]（眼的左右/嘴角的左右按 x 坐标自动判定，
 * 输出始终为正向不镜像，符合 ArcFace 训练对齐）
 * 返回 size x size BGR 8UC3
 */
cv::Mat align_face_arcface(const cv::Mat &bgr_img, const ponit_t pts[5], int size = 112);

#endif  // _FACE_ALIGN_H_
