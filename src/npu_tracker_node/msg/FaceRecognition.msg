# 人脸识别结果（face_retina_node 发布，默认话题 /face_recognition）
# 所有坐标均为倒装纠正后的正向图像像素坐标

std_msgs/Header header

# 最大人脸框
int32 x1
int32 y1
int32 x2
int32 y2
float32 score              # RetinaFace 检测置信度 (0~1)

# 5 点关键点: [左眼x,左眼y, 右眼x,右眼y, 鼻尖x,鼻尖y, 左嘴角x,左嘴角y, 右嘴角x,右嘴角y]
float32[10] landmarks

bool known                 # 是否匹配到人脸库中已登记的人
string name                # 匹配到的名字；known=false 时为空字符串 ""
float32 similarity         # 与最相似已登记人脸的余弦相似度 (0~1)
