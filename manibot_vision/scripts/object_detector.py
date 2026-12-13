#!/usr/bin/env python3
"""
TensorRT inference backend (replaces ultralytics/PyTorch).
"""
import threading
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
import pycuda.autoinit


# ── COCO 80-class names (same order as YOLOv8 training) ─────────────
COCO_NAMES = [
    "person","bicycle","car","motorcycle","airplane","bus","train","truck",
    "boat","traffic light","fire hydrant","stop sign","parking meter","bench",
    "bird","cat","dog","horse","sheep","cow","elephant","bear","zebra",
    "giraffe","backpack","umbrella","handbag","tie","suitcase","frisbee",
    "skis","snowboard","sports ball","kite","baseball bat","baseball glove",
    "skateboard","surfboard","tennis racket","bottle","wine glass","cup",
    "fork","knife","spoon","bowl","banana","apple","sandwich","orange",
    "broccoli","cake","chair","couch","potted plant","bed","dining table",
    "toilet","tv","laptop","mouse","remote","keyboard","cell phone",
    "microwave","oven","toaster","sink","refrigerator","book","clock",
    "vase","scissors","teddy bear","hair drier","toothbrush"
]

TRT_LOGGER = trt.Logger(trt.Logger.WARNING)


class TRTInference:
    """Thin wrapper around a YOLOv8 TensorRT engine."""

    def __init__(self, engine_path: str):
        with open(engine_path, "rb") as f:
            runtime = trt.Runtime(TRT_LOGGER)
            self.engine = runtime.deserialize_cuda_engine(f.read())
        self.context = self.engine.create_execution_context()

        # Discover bindings
        self.input_name = None
        self.output_names = []
        self.bindings = []
        self.allocations = []
        self.output_shapes = {}
        self.input_shape = None

        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = self.engine.get_tensor_shape(name)
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            size = abs(int(np.prod(shape))) * np.dtype(dtype).itemsize

            dev_mem = cuda.mem_alloc(size)
            self.bindings.append(int(dev_mem))
            self.allocations.append(dev_mem)

            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self.input_name = name
                self.input_shape = tuple(shape)           # e.g. (1,3,640,640)
                self.context.set_tensor_address(name, int(dev_mem))
            else:
                self.output_names.append(name)
                self.output_shapes[name] = tuple(shape)   # e.g. (1,84,8400)
                self.context.set_tensor_address(name, int(dev_mem))

        self.stream = cuda.Stream()

    def infer(self, input_array: np.ndarray):
        """Run inference. input_array must be float32, matching self.input_shape."""
        cuda.memcpy_htod_async(
            self.allocations[0], input_array.ravel().astype(np.float32), self.stream
        )
        self.context.execute_async_v3(stream_handle=self.stream.handle)

        outputs = {}
        idx = 1                       # 0 is the input binding
        for name in self.output_names:
            shape = self.output_shapes[name]
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            host_buf = np.empty(shape, dtype=dtype)
            cuda.memcpy_dtoh_async(host_buf, self.allocations[idx], self.stream)
            outputs[name] = host_buf
            idx += 1

        self.stream.synchronize()
        return outputs


def preprocess(img_bgr: np.ndarray, input_shape: tuple):
    """Letterbox-resize + normalise to (1,3,H,W) float32."""
    _, _, inp_h, inp_w = input_shape
    h0, w0 = img_bgr.shape[:2]
    scale = min(inp_w / w0, inp_h / h0)
    nw, nh = int(w0 * scale), int(h0 * scale)
    resized = cv2.resize(img_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)

    canvas = np.full((inp_h, inp_w, 3), 114, dtype=np.uint8)
    dx, dy = (inp_w - nw) // 2, (inp_h - nh) // 2
    canvas[dy:dy+nh, dx:dx+nw] = resized

    blob = canvas[:, :, ::-1].astype(np.float32) / 255.0   # BGR→RGB, 0-1
    blob = blob.transpose(2, 0, 1)[np.newaxis]               # (1,3,H,W)
    return blob, scale, dx, dy


def postprocess(outputs: dict, conf_thresh: float,
                scale: float, dx: int, dy: int,
                orig_w: int, orig_h: int):
    """
    Parse raw YOLOv8 output → list of (x1,y1,x2,y2, conf, cls_id).
    Works for the standard (1,84,8400) output layout.
    """
    # Take the first (and usually only) output tensor
    out = list(outputs.values())[0]          # (1, 84, 8400)
    out = out[0]                              # (84, 8400)

    # YOLOv8 output: rows 0-3 = cx,cy,w,h  |  rows 4-83 = class scores
    preds = out.T                             # (8400, 84)

    # Class confidence
    class_scores = preds[:, 4:]               # (8400, 80)
    max_scores = class_scores.max(axis=1)
    mask = max_scores > conf_thresh
    preds = preds[mask]
    max_scores = max_scores[mask]
    cls_ids = class_scores[mask].argmax(axis=1)

    if len(preds) == 0:
        return []

    # cx,cy,w,h → x1,y1,x2,y2  (still in input-tensor coords)
    cx, cy, w, h = preds[:, 0], preds[:, 1], preds[:, 2], preds[:, 3]
    x1 = cx - w / 2
    y1 = cy - h / 2
    x2 = cx + w / 2
    y2 = cy + h / 2

    # Map back to original image coords
    x1 = ((x1 - dx) / scale).clip(0, orig_w)
    y1 = ((y1 - dy) / scale).clip(0, orig_h)
    x2 = ((x2 - dx) / scale).clip(0, orig_w)
    y2 = ((y2 - dy) / scale).clip(0, orig_h)

    # NMS
    boxes = np.stack([x1, y1, x2, y2], axis=1).astype(np.float32)
    scores = max_scores.astype(np.float32)
    indices = cv2.dnn.NMSBoxes(
        boxes.tolist(), scores.tolist(), conf_thresh, 0.45
    )
    if len(indices) == 0:
        return []
    indices = np.array(indices).flatten()

    detections = []
    for i in indices:
        detections.append((
            int(x1[i]), int(y1[i]), int(x2[i]), int(y2[i]),
            float(scores[i]), int(cls_ids[i])
        ))
    return detections


class ObjectDetector(Node):
    def __init__(self, initial_class: str):
        super().__init__("object_detector")

        engine_path = "/home/manibot/manibot_ws/src/manibot_vision/scripts/yolov8n.engine"
        self.get_logger().info(f"Loading TensorRT engine from: {engine_path}")
        self.trt_engine = TRTInference(engine_path)
        self.names = {i: n for i, n in enumerate(COCO_NAMES)}
        self.get_logger().info("TensorRT engine loaded successfully.")

        self.bridge = CvBridge()
        self.target_class = initial_class.strip().lower()
        self.get_logger().info(f"Tracking class → '{self.target_class}'")

        # ── Subscribers ──────────────────────────────────────────
        self.create_subscription(
            String, "/tracking/target_class", self.class_cb, 10
        )
        rgb_sub = message_filters.Subscriber(self, Image, "/camera/color/image_raw")
        depth_sub = message_filters.Subscriber(self, Image, "/camera/depth/image_raw")
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=0.05
        )
        self.sync.registerCallback(self.image_cb)

        # ── Publishers ───────────────────────────────────────────
        self.annotated_pub = self.create_publisher(Image,  "/yolo/annotated_image", 10)
        self.object_pub    = self.create_publisher(String, "/detected_object",       10)
        self.class_pub     = self.create_publisher(String, "/tracking/target_class", 10)

        self._start_timer = self.create_timer(0.5, self._publish_class_once)
        threading.Thread(target=self._input_loop, daemon=True).start()

    def _publish_class_once(self):
        self.class_pub.publish(String(data=self.target_class))
        self._start_timer.cancel()

    def _publish_class(self, cls):
        self.class_pub.publish(String(data=cls))

    def _input_loop(self):
        while True:
            print(f"\n[Currently tracking: '{self.target_class}']")
            new_class = input("Enter new class to track: ").strip().lower()
            if new_class:
                self.target_class = new_class
                self._publish_class(new_class)
                self.get_logger().info(f"Tracking class changed → '{self.target_class}'")
            else:
                print("No input — keeping current class.")

    def class_cb(self, msg):
        self.target_class = msg.data.strip().lower()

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

    def image_cb(self, rgb_msg, depth_msg):
        rgb   = self.bridge.imgmsg_to_cv2(rgb_msg,   "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")

        # ── TensorRT inference ───────────────────────────────────
        h0, w0 = rgb.shape[:2]
        blob, scale, dx, dy = preprocess(rgb, self.trt_engine.input_shape)
        outputs = self.trt_engine.infer(blob)
        detections = postprocess(outputs, 0.45, scale, dx, dy, w0, h0)

        best = None

        for (x1, y1, x2, y2, conf, cls_id) in detections:
            cls_name = self.names.get(cls_id, str(cls_id))
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            d_m = self._sample_depth(depth, cx, cy)

            label = f"{cls_name} {conf:.2f}"
            label += f" | {d_m:.2f}m" if d_m is not None else " | ?m"
            cv2.rectangle(rgb, (x1, y1), (x2, y2), (80, 80, 80), 1)
            cv2.putText(rgb, label, (x1, y1 - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 80, 80), 1)

            if cls_name != self.target_class:
                continue

            area = (x2 - x1) * (y2 - y1)

            if best is None:
                best = dict(box=(x1,y1,x2,y2), cx=cx, cy=cy,
                            area=area, conf=conf, depth_m=d_m)
            else:
                both_valid = (d_m is not None) and (best["depth_m"] is not None)
                if both_valid:
                    if d_m < best["depth_m"]:
                        best = dict(box=(x1,y1,x2,y2), cx=cx, cy=cy,
                                    area=area, conf=conf, depth_m=d_m)
                elif d_m is None and best["depth_m"] is None:
                    if area > best["area"]:
                        best = dict(box=(x1,y1,x2,y2), cx=cx, cy=cy,
                                    area=area, conf=conf, depth_m=d_m)
                elif d_m is not None:
                    best = dict(box=(x1,y1,x2,y2), cx=cx, cy=cy,
                                area=area, conf=conf, depth_m=d_m)

        if best:
            bx1, by1, bx2, by2 = best["box"]
            d_str = f"{best['depth_m']:.2f}m" if best["depth_m"] is not None else "?m"
            cv2.rectangle(rgb, (bx1, by1), (bx2, by2), (0, 255, 0), 2)
            cv2.circle(rgb, (best["cx"], best["cy"]), 5, (0, 0, 255), -1)
            cv2.putText(rgb,
                        f"TARGET {self.target_class} {best['conf']:.2f} | {d_str}",
                        (bx1, by1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0,255,0), 2)
            self.object_pub.publish(
                String(data=f"{self.target_class},{best['cx']},{best['cy']},{best['area']}")
            )
        else:
            self.object_pub.publish(String(data="none,-1,-1,0"))

        ann = self.bridge.cv2_to_imgmsg(rgb, "bgr8")
        ann.header = rgb_msg.header
        self.annotated_pub.publish(ann)


def main():
    print("\n=== Object Follower Detector (TensorRT) ===")
    print("Available COCO classes: person, bottle, cup, chair, backpack, ...")
    target = input("Enter target class to follow: ").strip().lower()
    if not target:
        print("No class entered. Exiting.")
        return

    rclpy.init()
    node = ObjectDetector(initial_class=target)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()



