from dataclasses import asdict
import hashlib

import numpy as np
import pytest

from drone_ranging.acquisition.recording import FrameMetadata, Recording, RecordingWriter
from drone_ranging.jsonio import dumps, loads, read_json, write_json


def make_recording(path, count=1):
    with RecordingWriter(path, {'kind': 'test', 'exposure': 42}) as writer:
        for i in range(count):
            image = np.full((16, 20), i % 256, np.uint8)
            writer.append(image, FrameMetadata(i, i * 1000 + 30, i * 1000,
                          capture_clock='device', clock_uncertainty_ns=10,
                          source_frame_id=i * 2, dropped_since_previous=int(i > 0),
                          source_encoding='jpeg', camera_settings={'gain': 4},
                          reference_depth_m=.75, placement_id='placement-1'))


def rewrite_index(path, transform):
    rows = [loads(line) for line in (path / 'frames.jsonl').read_text().splitlines()]
    transform(rows)
    content = ''.join(dumps(row) + '\n' for row in rows).encode()
    (path / 'frames.jsonl').write_bytes(content)
    manifest = read_json(path / 'manifest.json')
    manifest['frames_sha256'] = hashlib.sha256(content).hexdigest()
    write_json(path / 'manifest.json', manifest)


def test_300_frame_roundtrip_preserves_pixels_and_metadata(tmp_path):
    path = tmp_path / 'recording'
    make_recording(path, 300)
    recording = Recording(path)
    assert len(recording) == 300
    assert recording.manifest['session'] == {'kind': 'test', 'exposure': 42}
    first_pass = list(recording)
    for i, frame in enumerate(first_pass):
        assert frame.image.shape == (16, 20) and frame.image.dtype == np.uint8
        assert np.all(frame.image == i % 256)
        assert frame.metadata == FrameMetadata(i, i * 1000 + 30, i * 1000,
                          capture_clock='device', clock_uncertainty_ns=10,
                          source_frame_id=i * 2, dropped_since_previous=int(i > 0),
                          source_encoding='jpeg', camera_settings={'gain': 4},
                          reference_depth_m=.75, placement_id='placement-1')
    assert [asdict(f.metadata) for f in recording] == [asdict(f.metadata) for f in first_pass]


def test_truncated_index_is_rejected(tmp_path):
    path = tmp_path / 'recording'
    make_recording(path, 2)
    index = path / 'frames.jsonl'
    index.write_bytes(index.read_bytes()[:-10])
    with pytest.raises(ValueError, match='checksum mismatch'):
        Recording(path)


def test_truncated_png_is_rejected(tmp_path):
    path = tmp_path / 'recording'
    make_recording(path)
    image = path / 'frames/00000000.png'
    image.write_bytes(image.read_bytes()[:40])
    with pytest.raises(ValueError, match='Image checksum'):
        list(Recording(path))


def test_interrupted_recording_cannot_replay(tmp_path):
    path = tmp_path / 'recording'
    with pytest.raises(RuntimeError):
        with RecordingWriter(path, {}) as writer:
            writer.append(np.zeros((10, 10), np.uint8), FrameMetadata(0, 0))
            raise RuntimeError('simulated disconnect')
    with pytest.raises(ValueError, match='not finalized'):
        Recording(path)


def test_refuses_overwrite_and_duplicate_ids(tmp_path):
    path = tmp_path / 'recording'
    with RecordingWriter(path, {}) as writer:
        image = np.zeros((10, 10), np.uint8)
        writer.append(image, FrameMetadata(0, 0))
        with pytest.raises(ValueError, match='Duplicate'):
            writer.append(image, FrameMetadata(0, 1))
    with pytest.raises(FileExistsError):
        RecordingWriter(path, {})


@pytest.mark.parametrize('path_value', ['../outside.png', '/tmp/outside.png'])
def test_path_traversal_rejected(tmp_path, path_value):
    path = tmp_path / 'recording'
    make_recording(path)
    rewrite_index(path, lambda rows: rows[0].update(path=path_value))
    with pytest.raises(ValueError, match='escapes'):
        Recording(path)


def test_symlink_escape_rejected(tmp_path):
    path = tmp_path / 'recording'
    make_recording(path)
    image = path / 'frames/00000000.png'
    outside = tmp_path / 'outside.png'
    image.rename(outside)
    image.symlink_to(outside)
    with pytest.raises(ValueError, match='escapes'):
        Recording(path)


def test_count_and_dimensions_checked(tmp_path):
    path = tmp_path / 'recording'
    make_recording(path)
    rewrite_index(path, lambda rows: rows[0].update(width=100))
    with pytest.raises(ValueError, match='dimension mismatch'):
        list(Recording(path))
    manifest = read_json(path / 'manifest.json')
    manifest['frame_count'] = 3
    write_json(path / 'manifest.json', manifest)
    with pytest.raises(ValueError, match='count mismatch'):
        Recording(path)


@pytest.mark.parametrize('kwargs', [dict(receive_timestamp_ns=-1), dict(frame_id=True),
                                    dict(reference_depth_m=float('nan')),
                                    dict(camera_settings={'gain': float('inf')}),
                                    dict(capture_clock='device')])
def test_bad_metadata_rejected(kwargs):
    fields = {'frame_id': 0, 'receive_timestamp_ns': 0, **kwargs}
    with pytest.raises((ValueError, TypeError)):
        FrameMetadata(**fields)


@pytest.mark.parametrize('manifest', [[], None, {'schema_version': 999}])
def test_malformed_manifest_fails_clearly(tmp_path, manifest):
    path = tmp_path / 'recording'
    make_recording(path)
    write_json(path / 'manifest.json', manifest)
    with pytest.raises(ValueError):
        Recording(path)
