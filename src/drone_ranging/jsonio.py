"""Strict JSON and stable configuration identities."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any


def dumps(value: Any) -> str:
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(",", ":"))


def _invalid_constant(value: str) -> None:
    raise ValueError(f"Nonfinite JSON number: {value}")


def loads(value: str) -> Any:
    return json.loads(value, parse_constant=_invalid_constant)


def read_json(path: str | Path) -> Any:
    return loads(Path(path).read_text())


def write_json(path: str | Path, value: Any) -> None:
    Path(path).write_text(json.dumps(value, allow_nan=False, sort_keys=True, indent=2) + "\n")


def identity(value: Any) -> str:
    return hashlib.sha256(dumps(value).encode()).hexdigest()
