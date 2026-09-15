import sensor, image, math

class BallDetector:
    def __init__(self, config):
        self.config = config

    def detect(self, img):
        cfg = self.config

        # 根据颜色阈值分割
        blobs = img.find_blobs(
            [cfg.ball_color_threshold],
            pixels_threshold=10,        # 放低到10像素就够
            area_threshold=10,
            merge=True
        )

        if not blobs:
            return None  # 没有任何色块

        # 只选面积最大的色块，不做圆度过滤
        best_blob = None
        max_area = 0

        for blob in blobs:
            if blob.area() < cfg.min_contour_area:
                continue
            if blob.area() > cfg.max_area:
                continue
            if blob.area() > max_area:
                max_area = blob.area()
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
