import numpy as np
from object_finder.locate import ObjectMemory, box_distance, pixel_to_point
import pytest


def test_distance_ignores_background_and_holes():
    depth = np.full((100, 100), 4.0)
    depth[20:80, 20:80] = 1.5
    depth[45:55, 30:70] = 0.0   # missing depth
    depth[30:70, 48:52] = 4.0   # background seen through the object
    assert box_distance(depth, (20, 20, 80, 80), 0.2, 5.0) == pytest.approx(1.5)


def test_distance_is_none_without_depth():
    assert box_distance(np.zeros((100, 100)), (20, 20, 80, 80), 0.2, 5.0) is None


def test_pixel_to_point():
    k = [500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1]
    assert pixel_to_point(320, 240, 2.0, k) == (0.0, 0.0, 2.0)
    assert pixel_to_point(570, 240, 2.0, k) == pytest.approx((1.0, 0.0, 2.0))


def test_memory_merges_and_confirms():
    memory = ObjectMemory(merge_distance=0.5, min_sightings=3)
    for x in (1.0, 1.1, 0.9):
        assert not memory.confirmed()
        memory.add('chair', (x, 0, 0), 0.5)
    memory.add('chair', (3.0, 0, 0), 0.5)
    memory.add('bottle', (1.0, 0, 0), 0.5)
    assert [(o.label, o.sightings) for o in memory.objects] == [
        ('chair', 3), ('chair', 1), ('bottle', 1)]
    assert memory.confirmed()[0].position[0] == pytest.approx(1.0)
