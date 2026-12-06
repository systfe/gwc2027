# 单帧通用视觉检测结果集合（与具体比赛商品类别和业务动作完全解耦）
std_msgs/Header header
uint32 image_width
uint32 image_height
float32 inference_duration
Detection[] detections
