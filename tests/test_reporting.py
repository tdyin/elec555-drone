import pytest

from drone_ranging.reporting import summarize


def row(placement, estimate, reference, reason='valid'):
    return {'metadata': {'placement_id': placement, 'reference_depth_m': reference,
                         'dropped_since_previous': 0},
            'estimate': {'valid': estimate is not None, 'depth_m': estimate,
                         'detected_ids': [0] if reason != 'no_tag' else [], 'reason': reason}}


def test_zero_valid_and_unreferenced_frames_have_unavailable_metrics():
    summary = summarize([row('bad', None, .5, 'no_tag'), row('good', .5, None)], 0)
    assert summary['pooled_frames']['valid_rate'] == .5
    assert summary['pooled_frames']['mae_m'] is None
    assert summary['placements']['bad']['valid_frames'] == 0
    assert summary['placements']['bad']['mae_m'] is None
    assert summary['placement_statistics']['mae_m']['contributing_placements'] == 0


def test_placement_average_does_not_weight_repeated_frames_as_replicates():
    summary = summarize([row('a', .6, .5)] * 100 + [row('b', .8, .5)], 0)
    assert summary['placement_statistics']['mae_m']['mean'] == pytest.approx(.2)
    assert summary['placement_statistics']['mae_m']['sample_std'] == pytest.approx(.141421356)
    assert summary['pooled_frames']['mae_m'] == pytest.approx(10.3 / 101)


def test_metrics_match_hand_calculation():
    result = summarize([row('a', .4, .5), row('a', .7, .5), row('a', None, .5, 'ambiguous_pose')], 0)
    p = result['placements']['a']
    assert p['valid_rate'] == pytest.approx(2 / 3)
    assert p['mae_m'] == pytest.approx(.15)
    assert p['bias_m'] == pytest.approx(.05)
    assert p['rmse_m'] == pytest.approx(.158113883)
    assert p['mean_absolute_relative_error_pct'] == pytest.approx(30)
    assert p['ambiguity_rate'] == pytest.approx(1 / 3)


def test_empty_recording_and_missing_placement_are_explicit():
    assert summarize([], 0)['pooled_frames']['valid_rate'] is None
    result = summarize([row(None, .6, .5)], 0)
    assert result['placements'] == {}
    assert result['unassigned_frames']['mae_m'] == pytest.approx(.1)
