from dataclasses import replace

import pytest

from drone_ranging.config import RangingConfig
from drone_ranging.jsonio import loads


@pytest.mark.parametrize('fields', [dict(fx=0), dict(fy=float('nan')), dict(width=320.5),
                                    dict(distortion=[0]), dict(provenance=''), dict(schema_version=2)])
def test_calibration_rejects_invalid_values(calibration, fields):
    with pytest.raises(ValueError):
        replace(calibration, **fields)


@pytest.mark.parametrize('fields', [dict(tag_size_m=0), dict(tag_id=999), dict(tag_id=-1),
                                    dict(min_depth_m=5), dict(max_hamming=3),
                                    dict(family='tag16h5'), dict(min_edge_px=float('inf'))])
def test_config_rejects_invalid_values(fields):
    with pytest.raises(ValueError):
        RangingConfig(**fields)


def test_stable_config_identity(config):
    assert RangingConfig().config_id == config.config_id
    assert replace(config, tag_size_m=.2).config_id != config.config_id
    with pytest.raises(ValueError):
        loads('{"fx": NaN}')
