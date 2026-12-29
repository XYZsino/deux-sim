"""Run in the SAM3 environment. Input is a single RGB image."""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image
import torch
from sam3.model_builder import build_sam3_image_model
from sam3.model.sam3_image_processor import Sam3Processor


@torch.inference_mode()
def segment(image, checkpoint):
    model = build_sam3_image_model(checkpoint_path=str(checkpoint), load_from_HF=False, device="cuda")
    processor = Sam3Processor(model, device="cuda", confidence_threshold=.25)
    masks, kinds, scores = [], [], []
    with torch.autocast("cuda", dtype=torch.bfloat16):
        state = processor.set_image(image)
        for kind, prompt in (("bread", "white paper bag"), ("mochi", "small round package")):
            processor.reset_all_prompts(state)
            state = processor.set_text_prompt(state=state, prompt=prompt)
            for mask, score in zip(state["masks"], state["scores"], strict=True):
                masks.append(mask.squeeze(0).cpu().numpy().astype(bool))
                kinds.append(kind)
                scores.append(score.item())
    return dict(masks=np.asarray(masks, bool).reshape(-1, image.height, image.width),
                kinds=np.asarray(kinds, str), scores=np.asarray(scores))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("image", type=Path)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    np.savez_compressed(args.output, **segment(Image.open(args.image).convert("RGB"), args.checkpoint))
