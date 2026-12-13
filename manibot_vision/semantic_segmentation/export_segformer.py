#!/usr/bin/env python3
from transformers import SegformerForSemanticSegmentation
import torch

print("Downloading SegFormer-B2 pretrained model...")
model = SegformerForSemanticSegmentation.from_pretrained(
    "nvidia/segformer-b2-finetuned-ade-512-512"
)
model.eval()
model = model.cuda()

dummy_input = torch.randn(1, 3, 512, 512).cuda()

print("Exporting to ONNX...")
torch.onnx.export(
    model,
    dummy_input,
    "segformer_b2_ade.onnx",
    opset_version=12,
    input_names=["input"],
    output_names=["output"],
    dynamic_axes={"input": {0: "batch_size"}, "output": {0: "batch_size"}}
)
print("✅ Done! segformer_b2_ade.onnx created successfully")
