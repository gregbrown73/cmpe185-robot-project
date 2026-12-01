"""One Webots controller session -> one shared run directory.

The student controller creates the ID and sends it to the evaluation Supervisor
through the existing telemetry channel. No file-based synchronization or access
to Supervisor ground truth is introduced into the student controller.
"""

from __future__ import annotations

from datetime import datetime
import os
from pathlib import Path
import re

_RUN_ID = re.compile(r"^run_\d{8}_\d{6}_\d{6}_p\d+$")


def create_run_directory(project_root: Path) -> Path:
    """Create a unique directory for one controller-process lifetime."""
    parent = project_root / "results"
    parent.mkdir(parents=True, exist_ok=True)
    for _ in range(10):
        run_id = "run_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + f"_p{os.getpid()}"
        directory = parent / run_id
        try:
            directory.mkdir()
            return directory
        except FileExistsError:
            continue
    raise RuntimeError("Could not allocate a new run directory")


def directory_from_run_id(project_root: Path, run_id: str) -> Path | None:
    """Accept only controller-generated IDs; never trust arbitrary paths in telemetry."""
    if not isinstance(run_id, str) or _RUN_ID.fullmatch(run_id) is None:
        return None
    return project_root / "results" / run_id


def latest_artifact(project_root: Path, filename: str) -> Path | None:
    """Find a recent file in the new per-run layout."""
    choices = list((project_root / "results").glob(f"run_*/{filename}"))
    return max(choices, key=lambda f: f.stat().st_mtime) if choices else None
