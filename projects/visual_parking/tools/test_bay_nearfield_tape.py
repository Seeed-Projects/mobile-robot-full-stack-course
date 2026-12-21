import cv2
import numpy as np
import pytest

from bay_observation import inner_edge, tape_inliers


def test_short_supported_tape_survives_dark_rows_before_its_run():
    longitudinal = np.array([3, 72, 78, 81, 84, 87, 90, 93, 96, 99.])
    inward = np.array([-8.5, -5.5, 6.5, 6.5, 6.5, 6.5, 6.5, 5.5, 5.5, 5.5])
    full_band = np.array([False, False] + [True]*8)

    use = tape_inliers(longitudinal, inward, full_band)
    assert np.array_equal(use, full_band)


@pytest.mark.parametrize('strip_width', (1, 2, 4))
def test_visible_tape_but_not_wire_next_to_the_blind_polygon(strip_width):
    image = np.full((420, 420, 3), 145, np.uint8)
    y, x = np.indices(image.shape[:2])
    support = ~((y < 349) & (x > y-96) & (x < 291) & (y >= 321))
    image[~support] = (20, 23, 29)
    image[274, 236] = 75
    image[343, 240] = 65
    if strip_width == 1:
        cv2.line(image, (250, 349), (250, 370), (20, 20, 20), 1, cv2.LINE_AA)
    else:
        image[349:371, 250:250+strip_width] = 35

    a, b, center = np.array([[244.75, 271.06], [247.80, 371.52], [299.0, 325.]])
    fitted = inner_edge(image, support, a, b, center)
    if strip_width < 4:
        assert fitted is None
    else:
        assert fitted is not None
        (start, end), = fitted[2]
        assert start[1] == pytest.approx(349, abs=1)
        assert end[1] == pytest.approx(370, abs=1)
        assert start[0] == pytest.approx(253.5, abs=.75)
        assert end[0] == pytest.approx(253.5, abs=.75)
