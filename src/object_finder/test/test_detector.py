import os

import numpy as np
from object_finder.detector import MODELS
import pytest

FOLDER = os.path.join(os.path.dirname(__file__), '..', 'models')


@pytest.mark.parametrize('size', (320, 416))
@pytest.mark.parametrize('name', MODELS)
def test_model_loads_and_blank_image_has_no_objects(name, size):
    detector_class, model_file, score = MODELS[name]
    detector = detector_class(os.path.join(FOLDER, model_file), score, input_size=size)
    assert detector.detect(np.full((480, 640, 3), 128, np.uint8)) == []
