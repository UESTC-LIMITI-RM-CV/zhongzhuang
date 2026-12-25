#!/usr/bin/env python3
"""Publish raw HIKROBOT MVS frames as sensor_msgs/Image for ROS 2 calibration."""

import argparse
import sys
from ctypes import POINTER, byref, c_ubyte, cast, memset, sizeof

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

MVS_PYTHON_DIR = "/opt/MVS/Samples/aarch64/Python/MvImport"
sys.path.insert(0, MVS_PYTHON_DIR)

from MvCameraControl_class import (  # noqa: E402
    MV_CC_DEVICE_INFO,
    MV_CC_DEVICE_INFO_LIST,
    MV_CC_PIXEL_CONVERT_PARAM_EX,
    MV_FRAME_OUT,
    MV_GIGE_DEVICE,
    MV_TRIGGER_MODE_OFF,
    MV_USB_DEVICE,
    MvCamera,
    PixelType_Gvsp_BGR8_Packed,
)


def decode_fixed_string(value):
    raw = bytes(value).split(b"\0", 1)[0]
    return raw.decode("utf-8", errors="replace")


def device_serial(info):
    if info.nTLayerType == MV_USB_DEVICE:
        return decode_fixed_string(info.SpecialInfo.stUsb3VInfo.chSerialNumber)
    if info.nTLayerType == MV_GIGE_DEVICE:
        return decode_fixed_string(info.SpecialInfo.stGigEInfo.chSerialNumber)
    return ""


class HikImagePublisher(Node):
    def __init__(self, args):
        super().__init__("hik_image_publisher")
        self.args = args
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image, args.image_topic, qos_profile_sensor_data
        )
        self.camera = None
        self.grabbing = False
        self.sdk_initialized = False
        self._open_camera()
        self.timer = self.create_timer(1.0 / max(args.fps, 1.0), self._publish_frame)
        self.get_logger().info(
            f"publishing {args.image_topic} from HIKROBOT {args.serial_number}"
        )

    def _open_camera(self):
        result = MvCamera.MV_CC_Initialize()
        if result != 0:
            raise RuntimeError(f"MV_CC_Initialize failed: 0x{result:08X}")
        self.sdk_initialized = True

        devices = MV_CC_DEVICE_INFO_LIST()
        result = MvCamera.MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, devices)
        if result != 0:
            raise RuntimeError(f"MV_CC_EnumDevices failed: 0x{result:08X}")

        selected = None
        for index in range(devices.nDeviceNum):
            info = cast(devices.pDeviceInfo[index], POINTER(MV_CC_DEVICE_INFO)).contents
            if not self.args.serial_number or device_serial(info) == self.args.serial_number:
                selected = info
                break
        if selected is None:
            raise RuntimeError(
                f"HIKROBOT camera {self.args.serial_number!r} was not found"
            )

        self.camera = MvCamera()
        result = self.camera.MV_CC_CreateHandle(selected)
        if result != 0:
            raise RuntimeError(f"MV_CC_CreateHandle failed: 0x{result:08X}")
        result = self.camera.MV_CC_OpenDevice()
        if result != 0:
            raise RuntimeError(f"MV_CC_OpenDevice failed: 0x{result:08X}")
        result = self.camera.MV_CC_SetEnumValue("TriggerMode", MV_TRIGGER_MODE_OFF)
        if result != 0:
            raise RuntimeError(f"set TriggerMode failed: 0x{result:08X}")
        result = self.camera.MV_CC_SetBayerCvtQuality(1)
        if result != 0:
            raise RuntimeError(f"set Bayer conversion quality failed: 0x{result:08X}")
        result = self.camera.MV_CC_StartGrabbing()
        if result != 0:
            raise RuntimeError(f"MV_CC_StartGrabbing failed: 0x{result:08X}")
        self.grabbing = True

    def _publish_frame(self):
        frame = MV_FRAME_OUT()
        memset(byref(frame), 0, sizeof(frame))
        result = self.camera.MV_CC_GetImageBuffer(frame, 1000)
        if result != 0:
            self.get_logger().warning(f"MV_CC_GetImageBuffer failed: 0x{result:08X}")
            return

        try:
            width = int(frame.stFrameInfo.nWidth)
            height = int(frame.stFrameInfo.nHeight)
            buffer_size = width * height * 3
            dst = (c_ubyte * buffer_size)()
            conversion = MV_CC_PIXEL_CONVERT_PARAM_EX()
            memset(byref(conversion), 0, sizeof(conversion))
            conversion.nWidth = width
            conversion.nHeight = height
            conversion.pSrcData = frame.pBufAddr
            conversion.nSrcDataLen = frame.stFrameInfo.nFrameLen
            conversion.enSrcPixelType = frame.stFrameInfo.enPixelType
            conversion.enDstPixelType = PixelType_Gvsp_BGR8_Packed
            conversion.pDstBuffer = dst
            conversion.nDstBufferSize = buffer_size

            result = self.camera.MV_CC_ConvertPixelTypeEx(conversion)
            if result != 0:
                self.get_logger().warning(
                    f"MV_CC_ConvertPixelTypeEx failed: 0x{result:08X}"
                )
                return

            bgr = np.frombuffer(dst, dtype=np.uint8).reshape(height, width, 3).copy()
            message = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.args.frame_id
            self.publisher.publish(message)
        finally:
            self.camera.MV_CC_FreeImageBuffer(frame)

    def close(self):
        if self.camera is None:
            return
        if self.grabbing:
            self.camera.MV_CC_StopGrabbing()
            self.grabbing = False
        self.camera.MV_CC_CloseDevice()
        self.camera.MV_CC_DestroyHandle()
        self.camera = None
        if self.sdk_initialized:
            MvCamera.MV_CC_Finalize()
            self.sdk_initialized = False


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--serial-number", default="DB1874371")
    parser.add_argument("--image-topic", default="/image_raw")
    parser.add_argument("--frame-id", default="camera_optical_frame")
    parser.add_argument("--fps", type=float, default=10.0)
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = None
    try:
        node = HikImagePublisher(args)
        rclpy.spin(node)
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
