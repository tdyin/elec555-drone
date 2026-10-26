import re

import cv2
import numpy as np
import pytest
from pupil_apriltags import Detector

from drone_ranging.cli import main
from drone_ranging.target import POINTS_PER_MM, tag36h11_cells, tag_pdf


def _render(cells, cell_px=20, quiet_cells=2):
    image = np.where(np.kron(cells, np.ones((cell_px, cell_px))) > 0, 0, 255).astype(np.uint8)
    return cv2.copyMakeBorder(image, *(4 * [quiet_cells * cell_px]), cv2.BORDER_CONSTANT, value=255)


@pytest.mark.parametrize("tag_id", [0, 7, 586])
def test_cells_decode_as_requested_id(tag_id):
    cells = tag36h11_cells(tag_id)
    assert cells.shape == (8, 8)
    assert cells[0].all() and cells[-1].all() and cells[:, 0].all() and cells[:, -1].all()
    detections = Detector(families="tag36h11").detect(_render(cells))
    assert [(d.tag_id, d.hamming) for d in detections] == [(tag_id, 0)]


def test_pdf_black_cells_have_exact_physical_size():
    pdf = tag_pdf(0, 100.0, "letter")
    assert pdf.startswith(b"%PDF-1.4") and pdf.rstrip().endswith(b"%%EOF")
    assert b"/MediaBox [0 0 612.000 792.000]" in pdf
    rects = [tuple(map(float, m)) for m in re.findall(rb"([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) re", pdf)]
    cells = [r for r in rects if abs(r[2] - 12.5 * POINTS_PER_MM) < 1e-3]
    assert len(cells) == int(tag36h11_cells(0).sum())
    xs = [r[0] for r in cells] + [r[0] + r[2] for r in cells]
    assert max(xs) - min(xs) == pytest.approx(100 * POINTS_PER_MM, abs=1e-3)


def test_rejects_bad_inputs_and_existing_output(tmp_path):
    with pytest.raises(ValueError):
        tag36h11_cells(587)
    with pytest.raises(ValueError):
        tag_pdf(0, 200.0)
    path = tmp_path / "tag.pdf"
    assert main(["print-tag", "--output", str(path)]) == 0
    assert path.read_bytes() == tag_pdf()
    assert main(["print-tag", "--output", str(path)]) == 2
