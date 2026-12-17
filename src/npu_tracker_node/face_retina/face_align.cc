#include <cmath>
#include "face_align.h"

cv::Mat similarity_transform_ls(const std::vector<cv::Point2f> &src,
                                const std::vector<cv::Point2f> &dst) {
    int n = (int)src.size();
    double mpx = 0, mpy = 0, mqx = 0, mqy = 0;
    for (int i = 0; i < n; ++i) {
        mpx += src[i].x;
        mpy += src[i].y;
        mqx += dst[i].x;
        mqy += dst[i].y;
    }
    mpx /= n; mpy /= n; mqx /= n; mqy /= n;

    // 复数形式最小二乘：q = c * p + t, c = a + i b
    // c = sum(conj(p) * q) / sum(|p|^2)
    double a_num = 0, b_num = 0, den = 0;
    for (int i = 0; i < n; ++i) {
        double px = src[i].x - mpx, py = src[i].y - mpy;
        double qx = dst[i].x - mqx, qy = dst[i].y - mqy;
        a_num += px * qx + py * qy;
        b_num += px * qy - py * qx;
        den += px * px + py * py;
    }
    double a = 1.0, b = 0.0;
    if (den > 1e-9) {
        a = a_num / den;
        b = b_num / den;
    }
    // 矩阵 [[a, -b],[b, a]] + 平移
    double tx = mqx - (a * mpx - b * mpy);
    double ty = mqy - (b * mpx + a * mpy);
    return (cv::Mat_<double>(2, 3) << a, -b, tx, b, a, ty);
}

cv::Mat align_face_arcface(const cv::Mat &bgr_img, const ponit_t pts[5], int size) {
    // RetinaFace 关键点: [眼, 眼, 鼻尖, 嘴角, 嘴角]
    cv::Point2f p0((float)pts[0].x, (float)pts[0].y);
    cv::Point2f p1((float)pts[1].x, (float)pts[1].y);
    cv::Point2f p2((float)pts[2].x, (float)pts[2].y);
    cv::Point2f p3((float)pts[3].x, (float)pts[3].y);
    cv::Point2f p4((float)pts[4].x, (float)pts[4].y);

    // 按 x 坐标判定左右，保证输出正向不镜像
    cv::Point2f eye_l = (p0.x <= p1.x) ? p0 : p1;
    cv::Point2f eye_r = (p0.x <= p1.x) ? p1 : p0;
    cv::Point2f mouth_l = (p3.x <= p4.x) ? p3 : p4;
    cv::Point2f mouth_r = (p3.x <= p4.x) ? p4 : p3;

    std::vector<cv::Point2f> src = {eye_l, eye_r, p2, mouth_l, mouth_r};

    // ArcFace 112x112 标准关键点 (insightface arcface_dst)
    const float s = (float)size / 112.0f;
    std::vector<cv::Point2f> dst = {
        {38.2946f * s, 51.6963f * s},
        {73.5318f * s, 51.5014f * s},
        {56.0252f * s, 71.7366f * s},
        {41.5493f * s, 92.3655f * s},
        {70.7299f * s, 92.2041f * s},
    };

    cv::Mat M = similarity_transform_ls(src, dst);
    cv::Mat out;
    cv::warpAffine(bgr_img, out, M, cv::Size(size, size), cv::INTER_LINEAR,
                   cv::BORDER_REPLICATE);
    return out;
}
