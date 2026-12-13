#!/usr/bin/env python3
"""
face_recognition_node.py
-------------------------
Industrial-style real-time face detection + recognition + on-the-fly
enrollment for a ROS2 (Jazzy) mobile robot with a depth camera
(Astra Pro via astra_camera) and a Jetson Orin Nano Super.

Pipeline (per color frame):
  1. Detect faces            -> OpenCV YuNet          (cv2.FaceDetectorYN)
  2. Track faces across frames -> lightweight IoU tracker (own IDs, no re-training)
  3. Extract 128-d embedding -> OpenCV SFace           (cv2.FaceRecognizerSF)
  4. Match embedding against a persistent face database (cosine similarity)
  5. If a face is new (no match) and stays stable for N frames with good
     image quality -> ask the operator (terminal input) for a name,
     average several embeddings, and save it to disk. From then on the
     robot recognizes that person automatically, even after a restart.

Why YuNet + SFace instead of a heavier model:
  - Both ship inside stock OpenCV (>= 4.5.4, main "objdetect" module, NOT
    opencv-contrib) -> no extra recompilation needed on the Jetson.
  - Together they run at several hundred FPS at 320x320 on a Jetson's
    CPU alone, so identification is limited by the camera, not the model.
  - They are the same family of models used in a huge number of shipped
    products (Android FaceUnlock-class front ends, retail people-counters),
    which is what "industrial" typically means in practice: small, fast,
    well understood accuracy/threshold behavior, no GPU dependency.

Author: generated for manibot_vision
"""

import json
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


# --------------------------------------------------------------------------- #
# Face database: persistent, on-disk, independent of the colcon build space
# --------------------------------------------------------------------------- #
class FaceDatabase:
    """Stores {name: [embedding, embedding, ...]} on disk as JSON.

    Multiple embeddings per person ("gallery") make matching far more
    robust to lighting/angle/expression changes than a single reference
    vector. Old samples are dropped (FIFO) past max_samples_per_person.
    """

    def __init__(self, path: str, max_samples_per_person: int = 20):
        self.path = path
        self.max_samples_per_person = max_samples_per_person
        self.people: Dict[str, List[np.ndarray]] = {}
        self._lock = threading.RLock()
        self._load()

    def _load(self):
        if not os.path.isfile(self.path):
            return
        try:
            with open(self.path, "r") as f:
                raw = json.load(f)
            for name, vecs in raw.items():
                self.people[name] = [np.array(v, dtype=np.float32) for v in vecs]
        except Exception as e:
            # Never crash the node because of a corrupt DB file - back it up
            # and start fresh so the robot stays operational.
            backup = self.path + f".corrupt.{int(time.time())}"
            try:
                os.rename(self.path, backup)
            except OSError:
                pass
            print(f"[FaceDatabase] WARNING: failed to load DB ({e}); "
                  f"starting empty. Old file backed up to {backup}")

    def save(self):
        with self._lock:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp_path = self.path + ".tmp"
            serializable = {
                name: [v.tolist() for v in vecs] for name, vecs in self.people.items()
            }
            with open(tmp_path, "w") as f:
                json.dump(serializable, f)
            os.replace(tmp_path, self.path)  # atomic on POSIX

    def add_person(self, name: str, embeddings: List[np.ndarray]):
        with self._lock:
            existing = self.people.get(name, [])
            existing.extend(embeddings)
            # Keep only the most recent N samples per person.
            self.people[name] = existing[-self.max_samples_per_person:]
            self.save()

    def match(self, recognizer, embedding: np.ndarray,
              cosine_threshold: float) -> Tuple[Optional[str], float]:
        """Returns (best_name_or_None, best_cosine_score)."""
        best_name, best_score = None, -1.0
        with self._lock:
            for name, vecs in self.people.items():
                for v in vecs:
                    score = recognizer.match(
                        embedding, v, cv2.FaceRecognizerSF_FR_COSINE
                    )
                    if score > best_score:
                        best_score = score
                        best_name = name
        if best_name is not None and best_score >= cosine_threshold:
            return best_name, best_score
        return None, best_score

    def known_names(self) -> List[str]:
        with self._lock:
            return list(self.people.keys())


# --------------------------------------------------------------------------- #
# Per-face track (very small, dependency-free IoU tracker)
# --------------------------------------------------------------------------- #
@dataclass
class Track:
    track_id: int
    bbox: np.ndarray  # x, y, w, h
    last_seen: float
    name: Optional[str] = None
    best_score: float = -1.0
    state: str = "searching"          # searching -> pending_name -> known / ignored
    stable_unknown_frames: int = 0
    embeddings: List[np.ndarray] = field(default_factory=list)
    blur_scores: List[float] = field(default_factory=list)
    ignored_until: float = 0.0
    last_greet_time: float = 0.0
    distance_m: Optional[float] = None


def iou(a: np.ndarray, b: np.ndarray) -> float:
    ax1, ay1, aw, ah = a
    bx1, by1, bw, bh = b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


# --------------------------------------------------------------------------- #
# Main node
# --------------------------------------------------------------------------- #
class FaceRecognitionNode(Node):

    def __init__(self):
        super().__init__("face_recognition_node")

        script_dir = os.path.dirname(os.path.realpath(__file__))

        # ---- Parameters (all overridable from a YAML file / CLI) -------- #
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("use_depth", True)
        self.declare_parameter("sensor_qos", True)  # match camera's best-effort QoS

        self.declare_parameter(
            "detector_model_path",
            os.path.join(script_dir, "face_detection_yunet_2023mar.onnx"))
        self.declare_parameter(
            "recognizer_model_path",
            os.path.join(script_dir, "face_recognition_sface_2021dec.onnx"))
        self.declare_parameter(
            "database_path",
            os.path.expanduser("~/.manibot_faces/face_database.json"))

        self.declare_parameter("detection_score_threshold", 0.9)
        self.declare_parameter("nms_threshold", 0.3)
        self.declare_parameter("top_k", 5000)
        self.declare_parameter("match_cosine_threshold", 0.363)  # OpenCV-recommended
        self.declare_parameter("use_cuda", False)

        self.declare_parameter("min_face_size_px", 60)
        self.declare_parameter("blur_var_threshold", 60.0)
        self.declare_parameter("stable_frames_required", 12)
        self.declare_parameter("min_embeddings_before_prompt", 4)
        self.declare_parameter("samples_per_enrollment", 6)
        self.declare_parameter("max_enrollment_distance_m", 3.0)
        self.declare_parameter("re_ask_cooldown_sec", 20.0)
        self.declare_parameter("recognition_greet_cooldown_sec", 30.0)
        self.declare_parameter("track_timeout_sec", 1.5)
        self.declare_parameter("track_iou_threshold", 0.3)
        self.declare_parameter("publish_annotated_image", True)

        gp = self.get_parameter
        self.image_topic = gp("image_topic").value
        self.depth_topic = gp("depth_topic").value
        self.use_depth = gp("use_depth").value
        self.sensor_qos_flag = gp("sensor_qos").value

        self.detector_model_path = gp("detector_model_path").value
        self.recognizer_model_path = gp("recognizer_model_path").value
        self.database_path = gp("database_path").value

        self.detection_score_threshold = float(gp("detection_score_threshold").value)
        self.nms_threshold = float(gp("nms_threshold").value)
        self.top_k = int(gp("top_k").value)
        self.match_cosine_threshold = float(gp("match_cosine_threshold").value)
        self.use_cuda = bool(gp("use_cuda").value)

        self.min_face_size_px = int(gp("min_face_size_px").value)
        self.blur_var_threshold = float(gp("blur_var_threshold").value)
        self.stable_frames_required = int(gp("stable_frames_required").value)
        self.min_embeddings_before_prompt = int(gp("min_embeddings_before_prompt").value)
        self.samples_per_enrollment = int(gp("samples_per_enrollment").value)
        self.max_enrollment_distance_m = float(gp("max_enrollment_distance_m").value)
        self.re_ask_cooldown_sec = float(gp("re_ask_cooldown_sec").value)
        self.recognition_greet_cooldown_sec = float(gp("recognition_greet_cooldown_sec").value)
        self.track_timeout_sec = float(gp("track_timeout_sec").value)
        self.track_iou_threshold = float(gp("track_iou_threshold").value)
        self.publish_annotated_image = bool(gp("publish_annotated_image").value)

        # ---- Validate model files exist before doing anything else ------ #
        for p in (self.detector_model_path, self.recognizer_model_path):
            if not os.path.isfile(p):
                raise FileNotFoundError(
                    f"Face model not found: {p}\n"
                    f"Download it first (see README / download_face_models.sh).")

        # ---- Build detector / recognizer --------------------------------- #
        backend_id = cv2.dnn.DNN_BACKEND_OPENCV
        target_id = cv2.dnn.DNN_TARGET_CPU
        if self.use_cuda:
            try:
                backend_id = cv2.dnn.DNN_BACKEND_CUDA
                target_id = cv2.dnn.DNN_TARGET_CUDA
            except AttributeError:
                self.get_logger().warn(
                    "use_cuda=True but this OpenCV build has no CUDA DNN support. "
                    "Falling back to CPU.")
                backend_id = cv2.dnn.DNN_BACKEND_OPENCV
                target_id = cv2.dnn.DNN_TARGET_CPU

        self.detector = cv2.FaceDetectorYN.create(
            self.detector_model_path, "", (320, 320),
            self.detection_score_threshold, self.nms_threshold, self.top_k,
            backend_id, target_id,
        )
        try:
            self.recognizer = cv2.FaceRecognizerSF.create(
                self.recognizer_model_path, "", backend_id, target_id)
        except TypeError:
            # Some OpenCV builds' python binding only take (model, config)
            self.recognizer = cv2.FaceRecognizerSF.create(
                self.recognizer_model_path, "")

        self._last_input_size = None  # (w, h) cache for setInputSize()

        # ---- Face database ------------------------------------------------ #
        self.db = FaceDatabase(self.database_path)
        self.get_logger().info(
            f"Loaded face database from {self.database_path} "
            f"({len(self.db.known_names())} known people: {self.db.known_names()})")

        # ---- Tracking state ------------------------------------------------ #
        self.tracks: Dict[int, Track] = {}
        self.next_track_id = 1
        self.state_lock = threading.RLock()
        self.enrollment_in_progress = False  # only ask one name at a time

        # ---- Depth cache ---------------------------------------------------- #
        self.latest_depth = None
        self.latest_depth_encoding = None
        self.latest_depth_stamp = 0.0

        # ---- ROS I/O --------------------------------------------------------- #
        self.bridge = CvBridge()

        if self.sensor_qos_flag:
            qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=5,
            )
        else:
            qos = 10

        self.create_subscription(Image, self.image_topic, self.image_callback, qos)
        if self.use_depth:
            self.create_subscription(Image, self.depth_topic, self.depth_callback, qos)

        self.annotated_pub = self.create_publisher(Image, "/face_recognition/annotated_image", 10)
        self.detections_pub = self.create_publisher(String, "/face_recognition/detections", 10)
        self.events_pub = self.create_publisher(String, "/face_recognition/events", 10)

        self.get_logger().info(
            f"face_recognition_node ready. Subscribed to '{self.image_topic}'. "
            f"Detector={os.path.basename(self.detector_model_path)}, "
            f"Recognizer={os.path.basename(self.recognizer_model_path)}.")

    # ------------------------------------------------------------------ #
    # Depth handling
    # ------------------------------------------------------------------ #
    def depth_callback(self, msg: Image):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.latest_depth_encoding = msg.encoding
            self.latest_depth_stamp = time.time()
        except CvBridgeError as e:
            self.get_logger().warn(f"depth conversion failed: {e}")

    def get_distance_m(self, cx: int, cy: int) -> Optional[float]:
        if self.latest_depth is None:
            return None
        if time.time() - self.latest_depth_stamp > 1.0:
            return None  # stale
        h, w = self.latest_depth.shape[:2]
        if not (0 <= cy < h and 0 <= cx < w):
            return None
        # sample a small patch median for robustness to holes/noise
        y0, y1 = max(0, cy - 2), min(h, cy + 3)
        x0, x1 = max(0, cx - 2), min(w, cx + 3)
        patch = self.latest_depth[y0:y1, x0:x1].astype(np.float32)
        patch = patch[patch > 0]
        if patch.size == 0:
            return None
        raw = float(np.median(patch))
        if self.latest_depth_encoding in ("16UC1",):
            return raw / 1000.0  # mm -> m
        return raw  # 32FC1 already in meters

    # ------------------------------------------------------------------ #
    # Image handling
    # ------------------------------------------------------------------ #
    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as e:
            self.get_logger().warn(f"image conversion failed: {e}")
            return

        h, w = frame.shape[:2]
        if self._last_input_size != (w, h):
            self.detector.setInputSize((w, h))
            self._last_input_size = (w, h)

        _, faces = self.detector.detect(frame)

        now = time.time()
        detections_payload = []

        with self.state_lock:
            matched_track_ids = set()

            if faces is not None:
                for face_row in faces:
                    bbox = face_row[:4].astype(np.int32)
                    bbox = self._clip_bbox(bbox, w, h)
                    if bbox[2] < self.min_face_size_px or bbox[3] < self.min_face_size_px:
                        continue

                    track = self._assign_track(bbox, now)
                    matched_track_ids.add(track.track_id)
                    track.bbox = bbox
                    track.last_seen = now

                    cx, cy = bbox[0] + bbox[2] // 2, bbox[1] + bbox[3] // 2
                    track.distance_m = self.get_distance_m(cx, cy)

                    crop = self._safe_crop(frame, bbox)
                    blur_score = self._blur_score(crop) if crop is not None else 0.0

                    try:
                        aligned = self.recognizer.alignCrop(frame, face_row)
                        feature = self.recognizer.feature(aligned).flatten()
                    except cv2.error as e:
                        self.get_logger().debug(f"align/feature failed: {e}")
                        continue

                    name, score = self.db.match(
                        self.recognizer, feature, self.match_cosine_threshold)

                    if name is not None:
                        self._handle_known(track, name, score, now)
                    else:
                        self._handle_unknown(track, feature, blur_score, now)

            self._cleanup_stale_tracks(now, matched_track_ids)
            detections_payload = self._build_payload()
            annotated = self._draw_overlay(frame.copy()) if self.publish_annotated_image else None

        # Publish outside the lock where possible
        self.detections_pub.publish(String(data=json.dumps(detections_payload)))
        if annotated is not None:
            out_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            out_msg.header = msg.header
            self.annotated_pub.publish(out_msg)

    # ------------------------------------------------------------------ #
    # Track <-> detection association (simple greedy IoU tracker)
    # ------------------------------------------------------------------ #
    def _assign_track(self, bbox: np.ndarray, now: float) -> Track:
        best_id, best_iou = None, self.track_iou_threshold
        for tid, tr in self.tracks.items():
            score = iou(tr.bbox, bbox)
            if score > best_iou:
                best_iou = score
                best_id = tid
        if best_id is not None:
            return self.tracks[best_id]

        tid = self.next_track_id
        self.next_track_id += 1
        tr = Track(track_id=tid, bbox=bbox, last_seen=now)
        self.tracks[tid] = tr
        return tr

    def _cleanup_stale_tracks(self, now: float, matched_ids: set):
        stale = [tid for tid, tr in self.tracks.items()
                 if tid not in matched_ids and now - tr.last_seen > self.track_timeout_sec]
        for tid in stale:
            del self.tracks[tid]

    # ------------------------------------------------------------------ #
    # Known / unknown handling
    # ------------------------------------------------------------------ #
    def _handle_known(self, track: Track, name: str, score: float, now: float):
        was_new_or_different = (track.name != name)
        track.name = name
        track.best_score = score
        track.state = "known"
        track.stable_unknown_frames = 0
        track.embeddings.clear()
        track.blur_scores.clear()

        if was_new_or_different and (now - track.last_greet_time) > self.recognition_greet_cooldown_sec:
            track.last_greet_time = now
            self.get_logger().info(f"Recognized '{name}' (score={score:.3f}, track={track.track_id})")
            self.events_pub.publish(String(data=f"RECOGNIZED:{name}"))

    def _handle_unknown(self, track: Track, embedding: np.ndarray,
                         blur_score: float, now: float):
        if track.state == "known":
            # Was known, momentarily failed to match (angle/lighting) -> don't
            # immediately treat as a brand-new unknown person.
            track.state = "searching"

        if track.state == "ignored" and now < track.ignored_until:
            return  # user skipped naming this face recently, don't nag them

        if track.state == "pending_name":
            # Enrollment prompt already in flight for this track; just keep
            # collecting good-quality samples while we wait for the answer.
            if blur_score >= self.blur_var_threshold and len(track.embeddings) < self.samples_per_enrollment:
                track.embeddings.append(embedding)
                track.blur_scores.append(blur_score)
            return

        track.state = "searching"
        track.stable_unknown_frames += 1

        distance_ok = (track.distance_m is None or
                       track.distance_m <= self.max_enrollment_distance_m)

        if blur_score >= self.blur_var_threshold and distance_ok:
            track.embeddings.append(embedding)
            track.blur_scores.append(blur_score)
            if len(track.embeddings) > self.samples_per_enrollment:
                # keep the sharpest samples only
                order = np.argsort(track.blur_scores)[::-1][:self.samples_per_enrollment]
                track.embeddings = [track.embeddings[i] for i in order]
                track.blur_scores = [track.blur_scores[i] for i in order]

        ready = (track.stable_unknown_frames >= self.stable_frames_required and
                 len(track.embeddings) >= self.min_embeddings_before_prompt)

        if ready and not self.enrollment_in_progress:
            self.enrollment_in_progress = True
            track.state = "pending_name"
            self.get_logger().info(
                f"New face stable (track={track.track_id}); asking operator for a name...")
            t = threading.Thread(target=self._prompt_for_name, args=(track.track_id,), daemon=True)
            t.start()

    # ------------------------------------------------------------------ #
    # Enrollment prompt (runs in a background thread; input() blocks it,
    # never the ROS image callback thread)
    # ------------------------------------------------------------------ #
    def _prompt_for_name(self, track_id: int):
        try:
            print("\n" + "=" * 60)
            print(f" New face detected (track #{track_id}).")
            name = input(" Enter this person's name (Enter to skip): ").strip()
            print("=" * 60 + "\n")
        except EOFError:
            name = ""

        with self.state_lock:
            track = self.tracks.get(track_id)
            self.enrollment_in_progress = False
            if track is None:
                return  # left the frame while we were typing

            if not name:
                track.state = "ignored"
                track.ignored_until = time.time() + self.re_ask_cooldown_sec
                track.stable_unknown_frames = 0
                track.embeddings.clear()
                track.blur_scores.clear()
                self.get_logger().info(f"Skipped naming track #{track_id}.")
                return

            embeddings = track.embeddings[:self.samples_per_enrollment]
            self.db.add_person(name, embeddings)
            track.name = name
            track.state = "known"
            track.stable_unknown_frames = 0
            track.embeddings.clear()
            track.blur_scores.clear()
            track.last_greet_time = time.time()

        self.get_logger().info(f"Enrolled '{name}' with {len(embeddings)} samples "
                                f"(track #{track_id}).")
        self.events_pub.publish(String(data=f"ENROLLED:{name}"))

    # ------------------------------------------------------------------ #
    # Helpers: crop / blur / drawing / payload
    # ------------------------------------------------------------------ #
    @staticmethod
    def _clip_bbox(bbox: np.ndarray, w: int, h: int) -> np.ndarray:
        x, y, bw, bh = bbox
        x = max(0, min(int(x), w - 1))
        y = max(0, min(int(y), h - 1))
        bw = max(1, min(int(bw), w - x))
        bh = max(1, min(int(bh), h - y))
        return np.array([x, y, bw, bh], dtype=np.int32)

    @staticmethod
    def _safe_crop(frame: np.ndarray, bbox: np.ndarray):
        x, y, w, h = bbox
        if w <= 0 or h <= 0:
            return None
        return frame[y:y + h, x:x + w]

    @staticmethod
    def _blur_score(crop: np.ndarray) -> float:
        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        return float(cv2.Laplacian(gray, cv2.CV_64F).var())

    def _build_payload(self) -> dict:
        faces = []
        for tr in self.tracks.values():
            faces.append({
                "track_id": tr.track_id,
                "name": tr.name,
                "state": tr.state,
                "score": round(float(tr.best_score), 3) if tr.best_score >= 0 else None,
                "bbox": [int(v) for v in tr.bbox],
                "distance_m": round(tr.distance_m, 2) if tr.distance_m is not None else None,
            })
        return {"stamp": time.time(), "faces": faces}

    def _draw_overlay(self, frame: np.ndarray) -> np.ndarray:
        for tr in self.tracks.values():
            x, y, w, h = tr.bbox
            if tr.state == "known":
                color = (0, 200, 0)
                label = f"{tr.name} ({tr.best_score:.2f})"
            elif tr.state == "pending_name":
                color = (0, 200, 255)
                label = "Waiting for name..."
            elif tr.state == "ignored":
                color = (128, 128, 128)
                label = "Unknown (skipped)"
            else:
                color = (0, 140, 255)
                label = "Identifying..."

            if tr.distance_m is not None:
                label += f" | {tr.distance_m:.2f}m"

            cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
            cv2.putText(frame, label, (x, max(0, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        return frame

    def destroy_node(self):
        try:
            self.db.save()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FaceRecognitionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
