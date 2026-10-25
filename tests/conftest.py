import numpy as np
import pytest

from drone_ranging.config import Calibration, RangingConfig


@pytest.fixture
def calibration():
    return Calibration(320, 320, 250.0, 250.0, 159.5, 159.5,
                       (0.0, 0.0, 0.0, 0.0, 0.0), "Synthetic test")


@pytest.fixture
def config():
    return RangingConfig()


@pytest.fixture
def blank():
    return np.full((320, 320), 255, np.uint8)
