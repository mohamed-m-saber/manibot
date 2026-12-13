#!/usr/bin/env python3
import torch
import clip
import cv2
from PIL import Image

class CLIPSceneRecognizer:
    def __init__(self):
        self.device = "cpu"  # Keep CLIP on CPU

        self.model, self.preprocess = clip.load("ViT-B/32", device=self.device)

        # 🔥 Better descriptive prompts (very important)
        self.labels = [
    "an indoor office room with desk and computer",
    "a modern office workspace with multiple desks",
    "a cozy bedroom with bed and furniture",
    "a living room with sofa and television",
    "a kitchen with appliances and cabinets",
    "a bathroom with sink and mirror",
    "a busy city street with cars and buildings",
    "a highway road with fast moving vehicles",
    "a narrow street in a city",
    "a shopping mall indoor corridor with shops",
    "a supermarket with shelves and products",
    "a restaurant with tables and chairs",
    "a classroom with desks and board",
    "a hospital room with medical equipment",
    "a green park with grass and trees",
    "a dense forest with tall trees",
    "a beach with sand and sea",
    "a mountain landscape with rocks",
    "a river or lake with water",
    "an airport terminal with passengers",
    "a train station platform",
    "an industrial area with machines",
    "a construction site with equipment",
    "a parking lot with cars",
    "a night street with lights and traffic"
]

        self.text = clip.tokenize(self.labels).to(self.device)

        # Cache text features (speed optimization)
        with torch.no_grad():
            self.text_features = self.model.encode_text(self.text)

    def predict(self, frame):
        # Resize for performance
        frame_small = cv2.resize(frame, (224, 224))

        image = Image.fromarray(cv2.cvtColor(frame_small, cv2.COLOR_BGR2RGB))
        image = self.preprocess(image).unsqueeze(0).to(self.device)

        with torch.no_grad():
            image_features = self.model.encode_image(image)

            # Normalize (improves stability)
            image_features /= image_features.norm(dim=-1, keepdim=True)
            text_features = self.text_features / self.text_features.norm(dim=-1, keepdim=True)

            logits = (image_features @ text_features.T).softmax(dim=-1)
            probs = logits.cpu().numpy()[0]

        best_idx = probs.argmax()
        return self.labels[best_idx]
