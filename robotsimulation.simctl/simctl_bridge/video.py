"""直接复制 Kit 的 LDR 视口缓冲，转交后台编码。视频不落到远端磁盘。"""

import asyncio
import ctypes
from io import BytesIO
import time

from omni.kit.viewport.utility import capture_viewport_to_buffer
from PIL import Image

from simctl.protocol import Fault, MAX_IMAGE


# 使用独立的函数签名，避免修改 Kit 其他扩展可能共用的 ctypes.pythonapi 函数对象。
_pointer = ctypes.PYFUNCTYPE(ctypes.c_void_p, ctypes.py_object, ctypes.c_char_p)(
    ("PyCapsule_GetPointer", ctypes.pythonapi))


async def snapshot(viewport):
    """回调传来的指针仅在回调期间有效。先校验 LDR 四通道布局，再一次性复制像素。"""
    result = {}

    def receive(capsule, size, width, height, pixel_format):
        name = str(pixel_format).upper()
        result["format"] = name
        if not (0 < width <= 4096 and 0 < height <= 4096 and size == width * height * 4):
            return
        if "B8G8R8A8" in name or "BGRA8" in name:
            layout = "BGRA"
        elif "R8G8B8A8" in name or "RGBA8" in name:
            layout = "RGBA"
        else:
            return
        try:
            address = _pointer(capsule, None)
            if address:
                result["frame"] = ((width, height), layout, ctypes.string_at(address, size))
                result["captured_ns"] = time.time_ns()
        except (ValueError, TypeError, ctypes.ArgumentError):
            return

    capture = capture_viewport_to_buffer(viewport, receive, is_hdr=False)
    await asyncio.wait_for(capture.wait_for_result(completion_frames=0), timeout=6)
    if "frame" not in result:
        raise Fault("NO_BUFFER", "未收到有效的四通道视口像素 " + result.get("format", "unknown"))
    return result


def jpeg(frame):
    """编码只访问属于本进程的像素副本，不跨线程读取 USD、纹理或物理状态。"""
    size, layout, rgba = frame
    with Image.frombytes("RGBA", size, rgba, "raw", layout) as image, BytesIO() as buffer:
        image.convert("RGB").save(buffer, "JPEG", quality=88, subsampling=0)
        if buffer.tell() > MAX_IMAGE:
            raise Fault("FRAME_SIZE", "编码后图像过大")
        return buffer.getvalue()
