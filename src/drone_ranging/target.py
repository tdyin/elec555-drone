"""Printable vector AprilTag targets at an exact physical size (B01)."""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

PAPER_MM = {"letter": (215.9, 279.4), "a4": (210.0, 297.0)}
POINTS_PER_MM = 72 / 25.4


def tag36h11_cells(tag_id: int) -> np.ndarray:
    """8x8 cells of a tag36h11 marker (1 = black), black border included, white border excluded."""
    if not 0 <= tag_id < 587:
        raise ValueError("tag36h11 IDs are 0-586")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    image = cv2.aruco.generateImageMarker(dictionary, tag_id, 8, borderBits=1)
    return (image < 128).astype(np.uint8)


def _text(x_mm: float, y_mm: float, size_pt: float, text: str) -> str:
    escaped = text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
    return (f"BT /F1 {size_pt:g} Tf {x_mm * POINTS_PER_MM:.3f} {y_mm * POINTS_PER_MM:.3f} Td "
            f"({escaped}) Tj ET")


def _rect(x_mm: float, y_mm: float, w_mm: float, h_mm: float) -> str:
    return " ".join(f"{v * POINTS_PER_MM:.4f}" for v in (x_mm, y_mm, w_mm, h_mm)) + " re"


def _ruler(x_mm: float, y_mm: float, length_mm: float, vertical: bool) -> list[str]:
    ops = []
    for mm in range(0, int(length_mm) + 1):
        tick = 4.0 if mm % 10 == 0 else 2.5 if mm % 5 == 0 else 1.5
        if vertical:
            ops.append(f"{x_mm * POINTS_PER_MM:.4f} {(y_mm + mm) * POINTS_PER_MM:.4f} m "
                       f"{(x_mm + tick) * POINTS_PER_MM:.4f} {(y_mm + mm) * POINTS_PER_MM:.4f} l")
        else:
            ops.append(f"{(x_mm + mm) * POINTS_PER_MM:.4f} {y_mm * POINTS_PER_MM:.4f} m "
                       f"{(x_mm + mm) * POINTS_PER_MM:.4f} {(y_mm + tick) * POINTS_PER_MM:.4f} l")
    if vertical:
        ops.append(f"{x_mm * POINTS_PER_MM:.4f} {y_mm * POINTS_PER_MM:.4f} m "
                   f"{x_mm * POINTS_PER_MM:.4f} {(y_mm + length_mm) * POINTS_PER_MM:.4f} l")
    else:
        ops.append(f"{x_mm * POINTS_PER_MM:.4f} {y_mm * POINTS_PER_MM:.4f} m "
                   f"{(x_mm + length_mm) * POINTS_PER_MM:.4f} {y_mm * POINTS_PER_MM:.4f} l")
    return ["0.15 w"] + ops + ["S"]


def _pdf(ops: list[str], width_mm: float, height_mm: float) -> bytes:
    content = "\n".join(ops).encode("ascii")
    page_w, page_h = (f"{v * POINTS_PER_MM:.3f}" for v in (width_mm, height_mm))
    objects = [
        b"<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        (f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {page_w} {page_h}] "
         f"/Resources << /Font << /F1 5 0 R >> >> /Contents 4 0 R >>").encode(),
        b"<< /Length %d >>\nstream\n" % len(content) + content + b"\nendstream",
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
    ]
    out = bytearray(b"%PDF-1.4\n")
    offsets = []
    for number, body in enumerate(objects, start=1):
        offsets.append(len(out))
        out += b"%d 0 obj\n" % number + body + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objects) + 1)
    out += b"".join(b"%010d 00000 n \n" % offset for offset in offsets)
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objects) + 1, xref)
    return bytes(out)


COMPACT_EDGE_MM = 7.0  # typical printer non-printable margin


def tag_pdf(tag_id: int = 0, size_mm: float = 100.0, paper: str = "letter",
            compact: bool = False) -> bytes:
    """One-page PDF with the tag's black square exactly ``size_mm`` wide, plus print-scale rulers.

    ``compact``: only the required 1-cell white border and a single ruler, so the
    largest possible tag fits the page (instructions are left off).
    """
    if paper not in PAPER_MM:
        raise ValueError(f"paper must be one of {sorted(PAPER_MM)}")
    width, height = PAPER_MM[paper]
    cell = size_mm / 8
    if compact:
        return _compact_tag_pdf(tag_id, size_mm, paper, width, height, cell)
    quiet = 2 * cell
    if size_mm + 2 * quiet > width - 40 or size_mm + 2 * quiet > height - 110:
        raise ValueError(f"A {size_mm} mm tag with its white border does not fit on {paper}")
    cells = tag36h11_cells(tag_id)
    left = (width - size_mm) / 2
    bottom = height - 15 - quiet - size_mm
    black = []
    for row in range(8):
        for col in range(8):
            if cells[row, col]:
                black.append(_rect(left + col * cell, bottom + (7 - row) * cell, cell, cell))
    ops = ["0 g", *black, "f"]
    ops += ["0.6 G", "0.3 w", "[2 2] 0 d",
            _rect(left - quiet, bottom - quiet, size_mm + 2 * quiet, size_mm + 2 * quiet), "S", "[] 0 d"]
    text_top = bottom - quiet - 10
    lines = [
        (11, f"AprilTag tag36h11  ID {tag_id}   -   black square {size_mm:g} mm x {size_mm:g} mm"),
        (9, "Print at 100% / Actual size (no 'fit to page'). Use matte paper; mount flat and rigid."),
        (9, "Cut on the dashed line or outside it: keep the white border (do not trim it off)."),
        (9, "Measure the black square edge to edge in BOTH directions with calipers."),
        (9, "Record the mean in metres as tag_size_m in configs/ranging.json, with uncertainty, in the B01 log."),
        (9, "Check both rulers against a real ruler before measuring the tag."),
    ]
    y = text_top
    for size, line in lines:
        ops.append(_text(left - quiet, y, size, line))
        y -= 6
    ruler_y = y - 8
    ops += ["0 G", *_ruler(left - quiet, ruler_y, 100, vertical=False),
            _text(left - quiet + 102, ruler_y, 8, "100 mm")]
    ruler_x = left + size_mm + quiet + 5
    ops += [*_ruler(ruler_x, bottom, 100, vertical=True), _text(ruler_x - 2, bottom + 103, 8, "100 mm")]
    ops.append(_text(left - quiet, 12, 7, f"elec555-drone target.py  |  {paper}  |  cell {cell:g} mm"))
    return _pdf(ops, width, height)


def _compact_tag_pdf(tag_id: int, size_mm: float, paper: str, width: float, height: float,
                     cell: float) -> bytes:
    quiet = cell  # tag36h11 needs exactly one white cell around the black square
    total = size_mm + 2 * quiet
    if total > width - 2 * COMPACT_EDGE_MM or total + 40 > height - 2 * COMPACT_EDGE_MM:
        raise ValueError(f"A {size_mm} mm tag with its white border does not fit on {paper}")
    cells = tag36h11_cells(tag_id)
    left = (width - size_mm) / 2
    bottom = height - COMPACT_EDGE_MM - quiet - size_mm
    black = [_rect(left + col * cell, bottom + (7 - row) * cell, cell, cell)
             for row in range(8) for col in range(8) if cells[row, col]]
    ops = ["0 g", *black, "f",
           "0.6 G", "0.3 w", "[2 2] 0 d", _rect(left - quiet, bottom - quiet, total, total), "S", "[] 0 d"]
    ruler_y = bottom - quiet - 15
    ops += ["0 G", *_ruler(left - quiet, ruler_y, 100, vertical=False),
            _text(left - quiet + 102, ruler_y, 8, "100 mm"),
            _text(left - quiet, ruler_y - 12, 9,
                  f"tag36h11 ID {tag_id}, black square {size_mm:g} mm. Print at 100% / Actual size; "
                  "keep the white border; measure the black square."),
            _text(left - quiet, 12, 7, f"elec555-drone target.py  |  {paper}  |  compact  |  cell {cell:g} mm")]
    return _pdf(ops, width, height)


def write_tag_pdf(path: str | Path, tag_id: int = 0, size_mm: float = 100.0,
                  paper: str = "letter", compact: bool = False) -> Path:
    path = Path(path)
    with path.open("xb") as stream:
        stream.write(tag_pdf(tag_id, size_mm, paper, compact))
    return path


def checkerboard_pdf(columns: int = 7, rows: int = 5, square_mm: float = 25.0,
                     paper: str = "letter") -> bytes:
    """Landscape PDF of a checkerboard with ``columns`` x ``rows`` inner corners and exact square size."""
    if paper not in PAPER_MM:
        raise ValueError(f"paper must be one of {sorted(PAPER_MM)}")
    if columns < 3 or rows < 3:
        raise ValueError("Need at least 3x3 inner corners")
    height, width = PAPER_MM[paper]
    board_w, board_h = (columns + 1) * square_mm, (rows + 1) * square_mm
    if board_w + 50 > width or board_h + 15 + 50 > height:
        raise ValueError(f"A {columns}x{rows} board of {square_mm} mm squares does not fit on {paper}")
    left = (width - board_w) / 2
    bottom = height - 15 - board_h
    black = [_rect(left + c * square_mm, bottom + (rows - r) * square_mm, square_mm, square_mm)
             for r in range(rows + 1) for c in range(columns + 1) if (r + c) % 2 == 0]
    ops = ["0 g", *black, "f"]
    y = bottom - 10
    lines = [
        (11, f"Checkerboard: {columns} x {rows} inner corners ({columns + 1} x {rows + 1} squares), "
             f"square {square_mm:g} mm"),
        (9, "Print at 100% / Actual size. Glue flat to rigid board (foam board or glass); no bubbles or bends."),
        (9, f"Measure across several squares with calipers and use the result: "
            f"drone-ranging calibrate --columns {columns} --rows {rows} --square-m <measured>"),
    ]
    for size, line in lines:
        ops.append(_text(left, y, size, line))
        y -= 6
    ruler_y = y - 6
    ops += ["0 G", *_ruler(left, ruler_y, 100, vertical=False), _text(left + 102, ruler_y, 8, "100 mm")]
    ruler_x = left + board_w + 8
    ops += [*_ruler(ruler_x, bottom, 100, vertical=True), _text(ruler_x - 2, bottom + 103, 8, "100 mm")]
    ops.append(_text(left, 8, 7, f"elec555-drone target.py  |  {paper} landscape  |  B03"))
    return _pdf(ops, width, height)


def write_checkerboard_pdf(path: str | Path, columns: int = 7, rows: int = 5,
                           square_mm: float = 25.0, paper: str = "letter") -> Path:
    path = Path(path)
    with path.open("xb") as stream:
        stream.write(checkerboard_pdf(columns, rows, square_mm, paper))
    return path
