import sensor, image

class VisionConfig:
    """视觉参数配置
    2026-09-15 实测校准: L(0~100), A(24~111), B(26~93)
    """

    def __init__(self):
        # ========== 颜色阈值 (LAB) ==========
        self.ball_color_threshold = (0, 100, 24, 111, 26, 93)

        # ========== 图像预处理 ==========
        self.enable_binary = False
        self.enable_dilate = False
        self.dilate_count = 1

        # ========== 检测参数 ==========
        self.min_area = 20              # 降低，防止过滤掉小球
        self.max_area = 10000           # 放宽上限
        self.min_circularity = 0.2      # 降低圆度要求，先能检测到再说
        self.min_contour_area = 20      # 降低

        # ========== 镜头参数 ==========
        self.lens_correction = 1.2      # 降低矫正强度
