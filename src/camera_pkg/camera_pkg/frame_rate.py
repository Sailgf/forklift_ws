"""按单调时钟控制平均帧率，不阻塞 USB 读帧。"""
import math


class FrameRate:
    def __init__(self, fps):
        if not math.isfinite(fps) or fps < 0:
            raise ValueError('帧率必须是非负有限数')
        self.period = 1.0 / fps if fps else 0.0
        self.deadline = None

    def ready(self, now):
        if not self.period:
            return True
        if self.deadline is None:
            self.deadline = now
        # 提前到达几毫秒的帧也能入选，避免 30 Hz 定时器意外变成 15 Hz。
        if now + min(0.005, self.period / 4) < self.deadline:
            return False
        # 从计划时刻累加，避免把调度误差累积到下一帧。长时间停顿后不补发。
        self.deadline += self.period
        if self.deadline <= now:
            self.deadline = now + self.period
        return True
