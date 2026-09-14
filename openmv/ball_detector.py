import sensor, image, math

class BallDetector:
    """乒乓球检测器

    用法:
        config = VisionConfig()
        detector = BallDetector(config)
        result = detector.detect(img)
        if result:
            print(result["cx"], result["cy"], result["area"])
    """

    def __init__(self, config):
        self.config = config

    def detect(self, img):
        """对一帧图像执行乒乓球检测

        返回 dict:
            status: 1=检测到球, 0=未检测到
            cx: 球心横坐标 (0~319)
            cy: 球心纵坐标 (0~239)
            area: 像素面积
        如果没检测到，返回 None。
        """
        cfg = self.config

        # 镜头畸变矫正
        if cfg.lens_correction > 1.0:
            img.lens_corr(cfg.lens_correction)

        # 二值化（调试用）
        if cfg.enable_binary:
            img.binary([cfg.ball_color_threshold])

        # 根据颜色阈值分割
        blobs = img.find_blobs(
            [cfg.ball_color_threshold],
            pixels_threshold=cfg.min_area,
            area_threshold=cfg.min_area,
            merge=True
        )

        if not blobs:
            return None

        # 膨胀处理
        if cfg.enable_dilate:
            img.dilate(cfg.dilate_count)

        # 筛选最大且最圆的色块
        best_blob = None
        best_score = 0.0

        for blob in blobs:
            # 面积过滤
            if blob.area() < cfg.min_contour_area:
                continue
            if blob.area() > cfg.max_area:
                continue

            # 圆度过滤
            circularity = blob.roundness()
            if circularity < cfg.min_circularity:
                continue

            # 综合评分: 面积 × 圆度，选最优
            score = blob.area() * circularity
            if score > best_score:
                best_score = score
                best_blob = blob

        if best_blob is None:
            return None

        return {
            "status": 1,
            "cx": best_blob.cx(),
            "cy": best_blob.cy(),
            "area": best_blob.area(),
            "w": best_blob.w(),
            "h": best_blob.h(),
        }
