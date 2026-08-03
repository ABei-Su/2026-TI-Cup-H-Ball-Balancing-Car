[basic]
type = axmodel
model_npu = target_yolo11_320x256_npu2.axmodel
model_vnpu = target_yolo11_320x256_npu1.axmodel

[extra]
model_type = yolo11
type = detector
input_type = rgb
mean = 0,0,0
scale = 0.003921568627451,0.003921568627451,0.003921568627451
labels = target
input_cache = true
output_cache = true
input_cache_flush = false
output_cache_inval = true
