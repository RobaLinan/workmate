#!/usr/bin/env python3
"""Convert InsightFace ArcFace (w600k_mbf, MobileFaceNet) ONNX -> RKNN for RK3588.

Environment: rknn-toolkit2 == 2.5.0 (matches RetinaFace_mobile320.rknn compiler version).

Pipeline expected by face_retina_node:
  input  : 112x112 RGB uint8, HWC  (RKNN applies (x - 127.5) / 127.5 internally)
  output : 512-d float embedding (L2-normalized on device after inference)

Calibration dataset: aligned 112x112 face crops (arcface canonical 5-point alignment).
"""
import argparse
import numpy as np
import cv2


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument('--onnx', default='w600k_mbf.onnx', help='ArcFace ONNX path')
    ap.add_argument('--dataset', default='dataset.txt', help='calibration list (one image path per line)')
    ap.add_argument('--out', default='ArcFace_w600k_mbf.rknn', help='output rknn path')
    ap.add_argument('--platform', default='rk3588')
    ap.add_argument('--input-name', default='input.1', help='ONNX input tensor name')
    ap.add_argument('--input-size', default='1,3,112,112', help='comma separated N,C,H,W')
    return ap.parse_args()


def main():
    args = parse_args()
    from rknn.api import RKNN

    rknn = RKNN(verbose=False)
    print('--> Config model')
    ret = rknn.config(mean_values=[[127.5, 127.5, 127.5]],
                      std_values=[[127.5, 127.5, 127.5]],
                      target_platform=args.platform)
    if ret != 0:
        raise SystemExit('config failed: %d' % ret)

    print('--> Loading ONNX')
    input_size = [int(x) for x in args.input_size.split(',')]
    ret = rknn.load_onnx(model=args.onnx, inputs=[args.input_name], input_size_list=[input_size])
    if ret != 0:
        raise SystemExit('load_onnx failed: %d' % ret)

    print('--> Building (int8 quantization)')
    ret = rknn.build(do_quantization=True, dataset=args.dataset)
    if ret != 0:
        raise SystemExit('build failed: %d' % ret)

    print('--> Export RKNN')
    ret = rknn.export_rknn(args.out)
    if ret != 0:
        raise SystemExit('export_rknn failed: %d' % ret)

    rknn.release()
    print('saved:', args.out)


if __name__ == '__main__':
    main()
