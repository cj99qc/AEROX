"""Low resolution RTX camera capture and color-based pad observation."""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np


class PadCamera:
    """Capture RGB from a downward camera and classify the visible pad.

    Orange marks the origin and teal marks the delivery pad. A detection is
    returned only when at least 12 pixels pass the intentionally broad color
    mask. This is a synthetic-scene demo detector, not general perception.
    """
    def __init__(self, folder: str | Path, *, resolution=(160, 120)):
        from isaacsim.sensors.camera import Camera
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.camera = Camera(
            prim_path="/Drone/DownCamera", name="aerox_down_camera",
            frequency=10, resolution=resolution,
            translation=np.asarray((0., 0., .015)),
            orientation=np.asarray((1., 0., 0., 0.)), annotator_device="cpu")
        self.camera.set_local_pose(translation=np.asarray((0., 0., .015)),
                                   orientation=np.asarray((1., 0., 0., 0.)), camera_axes="usd")
        self.camera.set_clipping_range(.01, 20.)
        self.camera.initialize()
        self.index = 0

    @staticmethod
    def classify(rgb):
        image = np.asarray(rgb)
        if image.ndim != 3 or image.shape[2] < 3:
            return None
        pix = image[..., :3].astype(np.uint8)
        r, g, b = pix[..., 0], pix[..., 1], pix[..., 2]
        masks = {
            "origin": (r > 175) & (g > 25) & (g < 145) & (b < 90) & (r > g * 1.45),
            "delivery": (g > 75) & (b > 75) & (g > r * 1.2) & (b > r * 1.1),
        }
        scores = {key: int(mask.sum()) for key, mask in masks.items()}
        key = max(scores, key=scores.get)
        if scores[key] < 12:
            return {"pad": None, "pixels": scores[key]}
        ys, xs = np.nonzero(masks[key])
        return {"pad": key, "pixels": scores[key],
                "center_px": [float(xs.mean()), float(ys.mean())],
                "image_size": [int(pix.shape[1]), int(pix.shape[0])]}

    def update(self, record):
        """Call after app.update; save every tenth frame and return detection."""
        rgb = self.camera.get_rgb(device="cpu")
        if rgb is None:
            return None
        detection = self.classify(rgb)
        self.index += 1
        if self.index % 10 == 0:
            try:
                from PIL import Image
                Image.fromarray(np.asarray(rgb, dtype=np.uint8)).save(
                    self.folder / f"camera-{self.index:06d}.png")
            except ImportError:
                pass
            with (self.folder / "pad-detections.jsonl").open("a") as out:
                out.write(json.dumps({"timestamp": record.timestamp,
                                      "sequence_number": record.sequence_number,
                                      "detection": detection}) + "\n")
        return detection

    def close(self):
        self.camera.close()
