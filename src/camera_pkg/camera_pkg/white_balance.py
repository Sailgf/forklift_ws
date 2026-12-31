"""HP60C 的近中性色白平衡。只处理彩色像素，不修改原图、深度或相机内参。"""
import cv2
import numpy as np


class WhiteBalance:
    """从每帧估计通道增益，平滑变化以减轻视频闪烁。每台相机独立保存状态。"""

    def __init__(self):
        self.gains = np.ones(3, dtype=np.float32)
        self.levels = np.arange(256, dtype=np.float32)[:, None]

        # 高亮区渐变到原值。若直接给 255 乘不同增益，纯白会变成粉色或其他颜色。
        # 180 以下保持完整校正，255 时增益为 1，三通道白点不变。
        self.strength = np.clip((255-self.levels)/75, 0, 1)

    def apply(self, bgr):
        # 每隔 8 个像素抽样。这里的顺序始终是 B、G、R，不做通道交换。
        samples = bgr[::8, ::8].reshape(-1, 3)
        high = samples.max(axis=1)
        low = samples.min(axis=1)
        # 过暗、接近饱和的像素不能可靠地估计色偏。强烈的红蓝色货架也不宜当作灰色参照。
        mask = (low >= 24) & (high <= 235) & ((high-low) <= 0.35*high)
        if np.count_nonzero(mask) >= max(32, len(samples)//20):
            # 假设候选像素整体接近中性灰。用中位数抑制少数离群点，
            # 以三个通道的均值为目标，限制增益，避免过度放大暗部噪声。
            median = np.median(samples[mask], axis=0)
            target = np.clip(median.mean()/median, 0.80, 1.25)
        else:
            # 没有足够的近中性色时逐渐回到原图，避免沿用旧场景的偏色。
            target = np.ones(3)
        self.gains += 0.15 * (target-self.gains)
        # 三通道查找表把增益应用到所有像素。OpenCV 返回新数组，原始 BGR 图保持不变。
        table = np.clip(np.rint(self.levels*(1+self.strength*(self.gains-1))), 0, 255).astype(np.uint8)
        return cv2.LUT(bgr, table.reshape(256, 1, 3))
