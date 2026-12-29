"""两个节点共用的图像转换函数。这里直接展示 ROS Image 的内存布局。"""
import numpy as np
from sensor_msgs.msg import Image


def to_image(array, encoding, header):
    """把连续的 NumPy 像素写进 ROS 消息。彩色图是 bgr8，深度是 16UC1。"""
    array = np.ascontiguousarray(array)
    msg = Image()
    msg.header = header
    msg.height, msg.width = array.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0  # 本机及输出深度数组都用小端字节序
    msg.step = array.strides[0]  # 每行字节数，注意不是每行像素数
    msg.data = array.tobytes()
    return msg


def from_image(msg, encoding):
    """按行读取，兼容每行末尾存在填充字节的图像。"""
    if msg.encoding != encoding or not msg.width or not msg.height:
        raise ValueError(f'期望非空 {encoding} 图像，收到 {msg.encoding}')
    if encoding == 'bgr8':
        shape = (msg.height, msg.width, 3)
        dtype = np.uint8
        strides = (msg.step, 3, 1)
    else:
        shape = (msg.height, msg.width)
        dtype = '>u2' if msg.is_bigendian else '<u2'
        strides = (msg.step, 2)
    if msg.step < msg.width * strides[1] or len(msg.data) != msg.height * msg.step:
        raise ValueError('图像大小与 step、height 不匹配')
    return np.ndarray(shape, dtype=dtype, buffer=msg.data, strides=strides)
