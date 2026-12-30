"""Object detectors running on OpenCV's DNN module (no extra installs)."""
from dataclasses import dataclass

import cv2
import numpy as np

COCO_CLASSES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush',
)


@dataclass
class Detection:
    label: str
    score: float
    box: tuple  # x1, y1, x2, y2 in image pixels


class Detector:
    """Shared steps: resize the image, run the model, merge overlapping boxes."""

    classes = ()

    def __init__(self, model_path, score_threshold, nms_threshold=0.45,
                 input_size=416, threads=2):
        if input_size % 32:
            raise ValueError('input_size must be a multiple of 32')
        cv2.setNumThreads(threads)
        self.net = cv2.dnn.readNetFromONNX(model_path)
        self.score_threshold = score_threshold
        self.nms_threshold = nms_threshold
        self.input_size = input_size
        self.grid, self.strides = self._make_grid(input_size)

    @staticmethod
    def _make_grid(size):
        grids, strides = [], []
        for stride in (8, 16, 32):
            cells = size // stride
            xs, ys = np.meshgrid(np.arange(cells), np.arange(cells))
            grids.append(np.stack((xs, ys), axis=2).reshape(-1, 2))
            strides.append(np.full((cells * cells, 1), stride))
        return np.concatenate(grids), np.concatenate(strides)

    def to_input(self, padded):
        """Turn the padded BGR image into the model's input."""
        raise NotImplementedError

    def decode(self, output, wanted_ids):
        """Return corners, sizes (model pixels), class ids and scores above threshold."""
        raise NotImplementedError

    def detect(self, image, wanted=()):
        """Return the detections in a BGR image, limited to `wanted` labels if given."""
        height, width = image.shape[:2]
        ratio = min(self.input_size / height, self.input_size / width)
        resized = cv2.resize(image, (int(width * ratio), int(height * ratio)),
                             interpolation=cv2.INTER_AREA)
        padded = np.full((self.input_size, self.input_size, 3), 114, dtype=np.uint8)
        padded[:resized.shape[0], :resized.shape[1]] = resized

        self.net.setInput(self.to_input(padded))
        wanted_ids = [self.classes.index(name) for name in wanted or self.classes]
        corners, sizes, class_ids, scores = self.decode(self.net.forward()[0], wanted_ids)
        corners, sizes = corners / ratio, sizes / ratio

        detections = []
        for class_id in np.unique(class_ids):
            index = np.flatnonzero(class_ids == class_id)
            boxes = np.hstack((corners[index], sizes[index])).tolist()
            chosen = cv2.dnn.NMSBoxes(boxes, scores[index].tolist(),
                                      self.score_threshold, self.nms_threshold)
            for i in np.array(chosen, dtype=int).flatten():
                x, y, w, h = boxes[i]
                detections.append(Detection(
                    self.classes[class_id], float(scores[index[i]]),
                    (max(0, int(x)), max(0, int(y)),
                     min(width, int(x + w)), min(height, int(y + h)))))
        return detections


class CocoDetector(Detector):
    """YOLOX, 80 everyday objects."""

    classes = COCO_CLASSES

    def to_input(self, padded):
        # YOLOX takes plain 0-255 BGR values, without scaling.
        return padded.transpose(2, 0, 1)[None].astype(np.float32)

    def decode(self, output, wanted_ids):
        class_scores = output[:, 4:5] * output[:, 5:]
        class_ids = class_scores.argmax(axis=1)
        scores = class_scores.max(axis=1)
        keep = (scores >= self.score_threshold) & np.isin(class_ids, wanted_ids)
        centers = (output[keep, :2] + self.grid[keep]) * self.strides[keep]
        sizes = np.exp(output[keep, 2:4]) * self.strides[keep]
        return centers - sizes / 2, sizes, class_ids[keep], scores[keep]


class ShoeDetector(Detector):
    """YOLOv8s trained on Open Images, cut down to its four footwear classes.

    The model gives 64 box values and then the scores for footwear, boot, sandal and
    high heels. They all count as "shoe".
    """

    classes = ('shoe',)

    def to_input(self, padded):
        return cv2.dnn.blobFromImage(padded, 1 / 255.0, swapRB=True)

    def decode(self, output, wanted_ids):
        output = output.T
        scores = 1 / (1 + np.exp(-output[:, 64:].max(axis=1)))
        keep = scores >= self.score_threshold
        # Each box side is a distribution over 0-15 grid cells; take its mean.
        sides = output[keep, :64].reshape(-1, 4, 16)
        sides = np.exp(sides - sides.max(axis=2, keepdims=True))
        sides = (sides * np.arange(16)).sum(axis=2) / sides.sum(axis=2)
        centers = self.grid[keep] + 0.5
        top_left = (centers - sides[:, :2]) * self.strides[keep]
        sizes = (sides[:, :2] + sides[:, 2:]) * self.strides[keep]
        return top_left, sizes, np.zeros(int(keep.sum()), dtype=int), scores[keep]


# Name: detector, model file, default score threshold
MODELS = {
    'shoe': (ShoeDetector, 'yolov8s_shoe_416.onnx', 0.25),
    'coco': (CocoDetector, 'yolox_nano.onnx', 0.4),
}
