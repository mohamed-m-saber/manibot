#!/usr/bin/env python3
"""
TensorRT inference backend (replaces ultralytics/PyTorch).
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
import message_filters
import tensorrt as trt
import pycuda.driver as cuda
import pycuda.autoinit  # initialises CUDA context automatically


# ── TensorRT logger ──────────────────────────────────────────────────────────
TRT_LOGGER = trt.Logger(trt.Logger.WARNING)


class TRTEngine:
    """Minimal TensorRT engine wrapper for YOLOv8."""

    def __init__(self, engine_path: str):
        with open(engine_path, "rb") as f, trt.Runtime(TRT_LOGGER) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        self.context = self.engine.create_execution_context()

        # Allocate host + device buffers for all bindings
        self.inputs, self.outputs, self.bindings = [], [], []
        self.stream = cuda.Stream()

        for i in range(self.engine.num_io_tensors):
            name  = self.engine.get_tensor_name(i)
            shape = self.engine.get_tensor_shape(name)
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            host_mem   = cuda.pagelocked_empty(trt.volume(shape), dtype)
            device_mem = cuda.mem_alloc(host_mem.nbytes)
            self.bindings.append(int(device_mem))
            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self.inputs.append({"host": host_mem, "device": device_mem, "name": name})
            else:
                self.outputs.append({"host": host_mem, "device": device_mem, "name": name})

    def infer(self, image_chw_norm: np.ndarray) -> np.ndarray:
        """
        image_chw_norm: float32 array of shape (3, 640, 640), values in [0, 1].
        Returns raw output array (e.g. shape (1, 84, 8400) for YOLOv8n).
        """
        np.copyto(self.inputs[0]["host"], image_chw_norm.ravel())
        cuda.memcpy_htod_async(self.inputs[0]["device"], self.inputs[0]["host"], self.stream)

        for inp in self.inputs:
            self.context.set_tensor_address(inp["name"], inp["device"])
        for out in self.outputs:
            self.context.set_tensor_address(out["name"], out["device"])

        self.context.execute_async_v3(stream_handle=self.stream.handle)

        for out in self.outputs:
            cuda.memcpy_dtoh_async(out["host"], out["device"], self.stream)
        self.stream.synchronize()

        # Return first output reshaped — YOLOv8n: (1, 84, 8400)
        out_shape = self.engine.get_tensor_shape(self.outputs[0]["name"])
        return self.outputs[0]["host"].reshape(out_shape)


# ── Pre/post-processing helpers ───────────────────────────────────────────────
INPUT_SIZE = 640  # YOLOv8 default


def preprocess(bgr_img: np.ndarray):
    """
    Letterbox-resize to INPUT_SIZExINPUT_SIZE, convert to CHW float32 [0,1].
    Returns (chw_array, scale, pad_x, pad_y) for later coordinate mapping.
    """
    h, w = bgr_img.shape[:2]
    scale = min(INPUT_SIZE / w, INPUT_SIZE / h)
    nw, nh = int(w * scale), int(h * scale)
    resized = cv2.resize(bgr_img, (nw, nh), interpolation=cv2.INTER_LINEAR)

    canvas = np.full((INPUT_SIZE, INPUT_SIZE, 3), 114, dtype=np.uint8)
    pad_x = (INPUT_SIZE - nw) // 2
    pad_y = (INPUT_SIZE - nh) // 2
    canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized

    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    chw = np.ascontiguousarray(rgb.transpose(2, 0, 1))
    return chw, scale, pad_x, pad_y


def postprocess(output: np.ndarray, scale: float, pad_x: int, pad_y: int,
                conf_thresh: float = 0.45, nms_thresh: float = 0.45,
                person_class: int = 0):
    """
    Parse YOLOv8 output (1, 84, 8400) → list of (x1,y1,x2,y2,conf) in
    original image coordinates.  Only class=0 (person) is returned.
    """
    # output shape: (1, 84, 8400)
    preds = output[0]  # (84, 8400)
    # rows 0-3: cx, cy, w, h  (in INPUT_SIZE space)
    # rows 4-83: class scores
    class_scores = preds[4 + person_class, :]          # (8400,)
    mask = class_scores >= conf_thresh
    if not mask.any():
        return []

    boxes_raw = preds[:4, mask].T                      # (N, 4)  cx,cy,w,h
    scores    = class_scores[mask]                     # (N,)

    # cx,cy,w,h → x1,y1,x2,y2 (still in letterboxed space)
    x1 = boxes_raw[:, 0] - boxes_raw[:, 2] / 2
    y1 = boxes_raw[:, 1] - boxes_raw[:, 3] / 2
    x2 = boxes_raw[:, 0] + boxes_raw[:, 2] / 2
    y2 = boxes_raw[:, 1] + boxes_raw[:, 3] / 2

    # Map back to original image space
    x1 = ((x1 - pad_x) / scale).astype(int)
    y1 = ((y1 - pad_y) / scale).astype(int)
    x2 = ((x2 - pad_x) / scale).astype(int)
    y2 = ((y2 - pad_y) / scale).astype(int)

    # NMS via OpenCV
    rects   = np.stack([x1, y1, x2 - x1, y2 - y1], axis=1).tolist()
    indices = cv2.dnn.NMSBoxes(rects, scores.tolist(), conf_thresh, nms_thresh)
    if len(indices) == 0:
        return []

    detections = []
    for i in (indices.flatten() if hasattr(indices, "flatten") else indices):
        detections.append((int(x1[i]), int(y1[i]), int(x2[i]), int(y2[i]), float(scores[i])))
    return detections


# ── ROS2 Node ────────────────────────────────────────────────────────────────
ENGINE_PATH = "/home/manibot/manibot_ws/src/manibot_vision/scripts/yolov8n.engine"


class HumanDetector(Node):
    def __init__(self):
        super().__init__("human_detector")

        self.get_logger().info("Loading TensorRT engine …")
        self.trt_engine = TRTEngine(ENGINE_PATH)
        self.get_logger().info("TensorRT engine loaded.")

        self.bridge = CvBridge()

        rgb_sub   = message_filters.Subscriber(self, Image, "/camera/color/image_raw")
        depth_sub = message_filters.Subscriber(self, Image, "/camera/depth/image_raw")
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=0.05
        )
        self.sync.registerCallback(self.image_cb)

        self.annotated_pub = self.create_publisher(Image, "/yolo/annotated_image", 10)
        self.object_pub    = self.create_publisher(String, "/detected_object", 10)
        self.get_logger().info("HumanDetector started — will follow the CLOSEST person.")

    # ── depth helper (unchanged) ──────────────────────────────────────────────
    def _sample_depth(self, depth_img, cx, cy, patch=7):
        h, w = depth_img.shape
        half = patch // 2
        vals = []
        for dy in range(-half, half + 1):
            for dx in range(-half, half + 1):
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < w and 0 <= ny < h:
                    v = depth_img[ny, nx]
                    if not (np.isnan(v) or np.isinf(v) or v <= 0):
                        vals.append(float(v))
        if not vals:
            return None
        med = float(np.median(vals))
        return med / 1000.0 if med > 20 else med

    # ── main callback (algorithm unchanged) ──────────────────────────────────
    def image_cb(self, rgb_msg, depth_msg):
        rgb   = self.bridge.imgmsg_to_cv2(rgb_msg,   "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")

        # ── TensorRT inference (replaces self.model(rgb, ...)) ───────────────
        chw, scale, pad_x, pad_y = preprocess(rgb)
        raw_output  = self.trt_engine.infer(chw)
        detections  = postprocess(raw_output, scale, pad_x, pad_y, conf_thresh=0.45)
        # detections: list of (x1, y1, x2, y2, conf)

        best = None

        for (x1, y1, x2, y2, conf) in detections:
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            d_m    = self._sample_depth(depth, cx, cy)
            area   = (x2 - x1) * (y2 - y1)

            label  = f"person {conf:.2f} | {d_m:.2f}m" if d_m is not None else f"person {conf:.2f} | ?m"
            cv2.rectangle(rgb, (x1, y1), (x2, y2), (80, 80, 80), 1)
            cv2.putText(rgb, label, (x1, y1 - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 80, 80), 1)

            if best is None:
                best = dict(box=(x1, y1, x2, y2), cx=cx, cy=cy,
                            area=area, conf=conf, depth_m=d_m)
            else:
                both_valid = (d_m is not None) and (best["depth_m"] is not None)
                if both_valid:
                    if d_m < best["depth_m"]:
                        best = dict(box=(x1, y1, x2, y2), cx=cx, cy=cy,
                                    area=area, conf=conf, depth_m=d_m)
                elif d_m is None and best["depth_m"] is None:
                    if area > best["area"]:
                        best = dict(box=(x1, y1, x2, y2), cx=cx, cy=cy,
                                    area=area, conf=conf, depth_m=d_m)
                elif d_m is not None:
                    best = dict(box=(x1, y1, x2, y2), cx=cx, cy=cy,
                                area=area, conf=conf, depth_m=d_m)

        if best:
            bx1, by1, bx2, by2 = best["box"]
            d_str = f"{best['depth_m']:.2f}m" if best["depth_m"] is not None else "?m"
            cv2.rectangle(rgb, (bx1, by1), (bx2, by2), (0, 255, 0), 2)
            cv2.circle(rgb, (best["cx"], best["cy"]), 5, (0, 0, 255), -1)
            cv2.putText(rgb, f"FOLLOW {best['conf']:.2f} | {d_str}",
                        (bx1, by1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
            self.object_pub.publish(
                String(data=f"person,{best['cx']},{best['cy']}")
            )
        else:
            self.object_pub.publish(String(data="none,-1,-1"))

        ann = self.bridge.cv2_to_imgmsg(rgb, "bgr8")
        ann.header = rgb_msg.header
        self.annotated_pub.publish(ann)


def main():
    rclpy.init()
    rclpy.spin(HumanDetector())
    rclpy.shutdown()

if __name__ == "__main__":
    main()



