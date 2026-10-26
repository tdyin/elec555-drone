import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

from drone_ranging.acquisition.recording import Recording
from drone_ranging.cli import main, replay
from drone_ranging.jsonio import read_json
from drone_ranging.synthetic import create_demo


def test_300_frame_end_to_end_replay_is_deterministic(tmp_path):
    root = create_demo(tmp_path / 'demo', 300)
    results = tmp_path / 'results'
    summary = replay(root / 'recording', root / 'calibration.json', root / 'ranging.json', results, True)
    assert summary['pooled_frames']['frames'] == 300
    assert summary['pooled_frames']['reasons'] == {
        'valid': 150, 'ambiguous_pose': 50, 'no_tag': 50, 'wrong_id': 50}
    assert summary['pooled_frames']['mae_m'] < .01
    assert len(list((results / 'overlays').glob('*.png'))) == 300
    assert not (results / 'INCOMPLETE').exists()
    assert cv2.imread(str(results / 'overlays/00000000.png')).shape == (320, 320, 3)
    second = tmp_path / 'second'
    replay(root / 'recording', root / 'calibration.json', root / 'ranging.json', second)
    assert (results / 'estimates.jsonl').read_bytes() == (second / 'estimates.jsonl').read_bytes()
    assert read_json(results / 'summary.json') == read_json(second / 'summary.json')


def test_import_images_preserves_order_and_unknown_capture_time(tmp_path):
    images = tmp_path / 'images'
    images.mkdir()
    cv2.imwrite(str(images / '002.png'), np.full((10, 10), 20, np.uint8))
    cv2.imwrite(str(images / '001.png'), np.full((10, 10), 10, np.uint8))
    output = tmp_path / 'recording'
    assert main(['record-images', str(images), '--output', str(output)]) == 0
    frames = list(Recording(output))
    assert np.all(frames[0].image == 10) and np.all(frames[1].image == 20)
    assert frames[0].metadata.capture_timestamp_ns is None
    assert frames[0].metadata.receive_clock == 'synthetic_import'
    assert main(['record-images', str(images), '--output', str(output)]) == 2


def test_cli_module_entrypoint_and_failures(tmp_path):
    result = subprocess.run([sys.executable, '-m', 'drone_ranging', '--help'],
                            text=True, capture_output=True)
    assert result.returncode == 0 and 'replay' in result.stdout
    assert main(['demo', '--output', str(tmp_path / 'bad'), '--frames', '0']) == 2
    assert not (tmp_path / 'bad').exists()


def test_corrupt_frame_keeps_output_marked_incomplete(tmp_path):
    root = create_demo(tmp_path / 'demo', 6)
    image = root / 'recording/frames/00000005.png'
    image.write_bytes(b'corrupt')
    output = tmp_path / 'result'
    assert main(['replay', str(root / 'recording'), '--calibration', str(root / 'calibration.json'),
                 '--config', str(root / 'ranging.json'), '--output', str(output)]) == 2
    assert (output / 'INCOMPLETE').exists()
    assert not (output / 'summary.json').exists()


def test_simulate_live_skips_frames_with_slow_detector(tmp_path, capsys):
    root = create_demo(tmp_path / "demo", 12)
    log = tmp_path / "status.jsonl"
    assert main(["simulate-live", str(root / "recording"), "--calibration", str(root / "calibration.json"),
                 "--config", str(root / "ranging.json"), "--fps", "100", "--duration-s", "1",
                 "--detector-delay-ms", "50", "--assumed-receive-delay-ms", "20",
                 "--log", str(log)]) == 0
    summary = json.loads(capsys.readouterr().out.strip().splitlines()[-2])
    assert summary["max_pending_frames"] <= 1 and summary["control_eligible"] is False
    assert summary["overwritten"] > summary["processed"]
    assert log.read_text().count("\n") >= 1
    assert main(["simulate-live", str(root / "recording"), "--calibration", str(root / "calibration.json"),
                 "--config", str(root / "ranging.json"), "--duration-s", "0.3", "--log", str(log)]) == 2
