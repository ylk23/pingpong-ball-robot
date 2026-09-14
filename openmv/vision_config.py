import sensor, image

class VisionConfig:
    """视觉参数配置

    所有可调参数集中在此，方便调试时快速修改。
    如果环境光线变化较大，建议重新用 OpenMV IDE 的阈值编辑器获取新阈值。
    """

    def __init__(self):
        # ========== 颜色阈值 (LAB 色彩空间) ==========
        # 橙色乒乓球阈值 — 需要根据实际光线环境调整
        # 用法: 在 OpenMV IDE 中运行 工具 → 机器视觉 → 阈值编辑器
        self.ball_color_threshold = (30, 60, 15, 70, -10, 40)

        # ========== 图像预处理 ==========
        self.enable_binary = False      # 是否二值化（调试用）
        self.enable_dilate = False      # 是否膨胀（填补空洞）
        self.dilate_count = 1

        # ========== 检测参数 ==========
        self.min_area = 50              # 最小像素面积，过滤噪点
        self.max_area = 5000            # 最大像素面积，过滤太大物体
        self.min_circularity = 0.5      # 最小圆度 (0~1)，乒乓球应接近圆形
        self.min_contour_area = 30      # 最小轮廓面积

        # ========== 镜头参数 ==========
        self.lens_correction = 1.8      # 镜头畸变矫正系数 (1.0=关闭)


    def print_config(self):
        """打印当前配置，方便调试"""
        print("=== Vision Config ===")
        print(f"  Threshold: {self.ball_color_threshold}")
        print(f"  Min area: {self.min_area}")
        print(f"  Max area: {self.max_area}")
        print(f"  Min circularity: {self.min_circularity}")
