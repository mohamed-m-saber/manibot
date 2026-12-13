#!/usr/bin/env python3
import cv2
import numpy as np
import tensorrt as trt
import pycuda.driver as cuda
import pycuda.autoinit
import time
from collections import deque

from semantic_segmentation.clip_scene import CLIPSceneRecognizer

TRT_LOGGER = trt.Logger(trt.Logger.WARNING)

np.random.seed(42)
COLORS = np.random.randint(0, 255, (150, 3), dtype=np.uint8)

CLASS_NAMES = {
0:"wall",1:"building",2:"sky",3:"floor",4:"tree",5:"ceiling",6:"road",7:"bed",8:"windowpane",
9:"grass",10:"cabinet",11:"sidewalk",12:"person",13:"earth",14:"door",15:"table",
16:"mountain",17:"plant",18:"curtain",19:"chair",20:"car",21:"water",22:"painting",
23:"sofa",24:"shelf",25:"house",26:"sea",27:"mirror",28:"rug",29:"field",30:"armchair",
31:"seat",32:"fence",33:"desk",34:"rock",35:"wardrobe",36:"lamp",37:"bathtub",
38:"railing",39:"cushion",40:"base",41:"box",42:"column",43:"signboard",44:"chest of drawers",
45:"counter",46:"sand",47:"sink",48:"skyscraper",49:"fireplace",50:"refrigerator",
51:"grandstand",52:"path",53:"stairs",54:"runway",55:"case",56:"pool table",
57:"pillow",58:"screen door",59:"stairway",60:"river",61:"bridge",62:"bookcase",
63:"blind",64:"coffee table",65:"toilet",66:"flower",67:"book",68:"hill",
69:"bench",70:"countertop",71:"stove",72:"palm",73:"kitchen island",74:"computer",
75:"swivel chair",76:"boat",77:"bar",78:"arcade machine",79:"hovel",
80:"bus",81:"towel",82:"light",83:"truck",84:"tower",85:"chandelier",
86:"awning",87:"streetlight",88:"booth",89:"television receiver",90:"airplane",
91:"dirt track",92:"apparel",93:"pole",94:"land",95:"bannister",
96:"escalator",97:"ottoman",98:"bottle",99:"buffet",100:"poster",
101:"stage",102:"van",103:"ship",104:"fountain",105:"conveyer belt",
106:"canopy",107:"washer",108:"plaything",109:"swimming pool",
110:"stool",111:"barrel",112:"basket",113:"waterfall",114:"tent",
115:"bag",116:"minibike",117:"cradle",118:"oven",119:"ball",
120:"food",121:"step",122:"tank",123:"trade name",124:"microwave",
125:"pot",126:"animal",127:"bicycle",128:"lake",129:"dishwasher",
130:"screen",131:"blanket",132:"sculpture",133:"hood",134:"sconce",
135:"vase",136:"traffic light",137:"tray",138:"ashcan",139:"fan",
140:"pier",141:"crt screen",142:"plate",143:"monitor",144:"bulletin board",
145:"shower",146:"radiator",147:"glass",148:"clock",149:"flag"
}

def load_engine(engine_path):
    with open(engine_path, "rb") as f:
        runtime = trt.Runtime(TRT_LOGGER)
        return runtime.deserialize_cuda_engine(f.read())

def allocate_buffers(engine):
    inputs, outputs, bindings = [], [], []
    stream = cuda.Stream()

    for i in range(engine.num_io_tensors):
        name = engine.get_tensor_name(i)
        dtype = trt.nptype(engine.get_tensor_dtype(name))
        shape = engine.get_tensor_shape(name)
        size = trt.volume(shape)

        host_mem = cuda.pagelocked_empty(size, dtype)
        device_mem = cuda.mem_alloc(host_mem.nbytes)

        bindings.append(int(device_mem))

        if engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
            inputs.append({"host": host_mem, "device": device_mem, "shape": shape})
        else:
            outputs.append({"host": host_mem, "device": device_mem, "shape": shape})

    return inputs, outputs, bindings, stream

def preprocess(frame):
    img = cv2.resize(frame, (512, 512))
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    img = img.astype(np.float32) / 255.0

    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    img = (img - mean) / std
    img = img.transpose(2, 0, 1)

    return np.ascontiguousarray(img[np.newaxis, :])

def postprocess(output, original_shape):
    seg_map = np.argmax(output, axis=1).squeeze()
    color_mask = COLORS[seg_map]

    color_mask = cv2.resize(
        color_mask,
        (original_shape[1], original_shape[0]),
        interpolation=cv2.INTER_NEAREST
    )

    return seg_map, color_mask

def main():
    print("Loading TensorRT engine...")
    engine = load_engine("/home/manibot/manibot_ws/src/manibot_vision/semantic_segmentation/segformer_b2_ade.engine")
    context = engine.create_execution_context()

    inputs, outputs, bindings, stream = allocate_buffers(engine)

    # 🔥 Initialize CLIP
    clip_model = CLIPSceneRecognizer()
    frame_id = 0
    scene = "Detecting..."

    # 🔥 Smoothing buffer
    scene_buffer = deque(maxlen=5)

    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    if not cap.isOpened():
        print("ERROR: Cannot open camera.")
        return

    prev_time = time.time()

    print("Running segmentation + CLIP scene recognition...")

    while True:
        ret, frame = cap.read()
        if not ret or frame is None:
            continue

        frame_id += 1

        # -------- Segmentation --------
        input_data = preprocess(frame)
        np.copyto(inputs[0]["host"], input_data.ravel())

        try:
            cuda.memcpy_htod_async(inputs[0]["device"], inputs[0]["host"], stream)

            for i in range(engine.num_io_tensors):
                name = engine.get_tensor_name(i)
                context.set_tensor_address(name, bindings[i])

            context.execute_async_v3(stream_handle=stream.handle)

            cuda.memcpy_dtoh_async(outputs[0]["host"], outputs[0]["device"], stream)
            stream.synchronize()

        except Exception as e:
            print("Inference error:", e)
            continue

        output_shape = outputs[0]["shape"]
        output_data = outputs[0]["host"].reshape(output_shape)

        seg_map, color_mask = postprocess(output_data, frame.shape)

        # -------- CLIP (every 10 frames) --------
        if frame_id % 20 == 0:
            new_scene = clip_model.predict(frame)
            scene_buffer.append(new_scene)

            # Majority vote (smoothing)
            scene = max(set(scene_buffer), key=scene_buffer.count)

        # -------- Overlay --------
        overlay = cv2.addWeighted(frame, 0.4, color_mask.astype(np.uint8), 0.6, 0)

        # Scene label
        cv2.rectangle(overlay, (0, 0), (500, 40), (0, 0, 0), -1)
        cv2.putText(
            overlay,
            f"Scene: {scene}",
            (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2
        )

        # FPS
        curr_time = time.time()
        fps = 1 / (curr_time - prev_time)
        prev_time = curr_time

        cv2.putText(
            overlay,
            f"FPS: {fps:.2f}",
            (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )

        # Legend (top classes)
        counts = np.bincount(seg_map.flatten(), minlength=150)
        top_classes = np.argsort(counts)[-10:]

        legend_y = 90
        for cls_id in top_classes:
            if counts[cls_id] == 0:
                continue

            name = CLASS_NAMES.get(cls_id, f"class_{cls_id}")
            color = tuple(int(c) for c in COLORS[cls_id])

            cv2.rectangle(overlay, (10, legend_y - 15), (30, legend_y), color, -1)
            cv2.putText(
                overlay,
                name,
                (35, legend_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1
            )
            legend_y += 25

        cv2.imshow("Segmentation + CLIP Scene", overlay)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
    print("Done.")

if __name__ == "__main__":
    main()
