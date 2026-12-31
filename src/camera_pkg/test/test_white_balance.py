"""验证颜色校正及原图保护，不依赖实际 USB 设备。"""
import numpy as np
from camera_pkg.white_balance import WhiteBalance


def test_blue_cast():
    wb = WhiteBalance()
    src = np.full((128, 128, 3), [160, 140, 120], np.uint8)
    before = src.copy()
    for _ in range(30):
        result = wb.apply(src)
    assert np.array_equal(src, before) and not np.shares_memory(src, result)
    assert result.shape == src.shape and result.dtype == np.uint8
    assert np.ptp(result[0, 0]) <= 2
    assert np.all((wb.gains >= .8) & (wb.gains <= 1.25))


def test_unreliable_reference():
    # 黑场、过曝、纯色及正常灰卡均不应凭空出现色偏。
    for color in ([0,0,0], [255,255,255], [200,30,30], [120,120,120]):
        src = np.full((128, 128, 3), color, np.uint8)
        assert np.array_equal(src, WhiteBalance().apply(src))


def test_highlight():
    # 场景偏蓝时仍须保留纯白区域，灰阶响应不能发生亮暗反转。
    wb = WhiteBalance()
    src = np.full((128, 256, 3), [160, 140, 120], np.uint8)
    src[1] = np.arange(256)[:, None]
    for _ in range(20):
        result = wb.apply(src)
    assert (result[1, -1] == 255).all()
    assert (np.diff(result[1].astype(int), axis=0) >= 0).all()
