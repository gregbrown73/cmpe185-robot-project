"""Controller crash diagnostics must stop wheels and persist the traceback."""
from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
STARTER = ROOT / "controllers" / "project_starter"
sys.path.insert(0, str(STARTER))


class ControllerFatalDiagnosticsTests(unittest.TestCase):
    def test_fatal_handler_stops_wheels_and_writes_traceback(self):
        path = STARTER / "project_starter.py"
        spec = importlib.util.spec_from_file_location("fatal_diag_project_starter", path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"controller": types.SimpleNamespace(Robot=object)}):
            spec.loader.exec_module(module)

        left = Mock()
        right = Mock()
        robot = Mock()
        robot.getTime.return_value = 12.5
        logger = Mock()
        debug_logger = Mock()
        with tempfile.TemporaryDirectory() as folder:
            run_dir = Path(folder)
            module._FATAL_RUNTIME.clear()
            module._remember_fatal_runtime(
                robot=robot, left_motor=left, right_motor=right,
                logger=logger, debug_logger=debug_logger, run_dir=run_dir,
            )
            try:
                raise RuntimeError("boom")
            except RuntimeError as exc:
                module._record_fatal_controller_error(exc)

            left.setVelocity.assert_called_once_with(0.0)
            right.setVelocity.assert_called_once_with(0.0)
            logger.write.assert_called_once()
            logger.close.assert_called_once()
            debug_logger.close.assert_called_once()
            text = (run_dir / "controller_fatal_error.txt").read_text(encoding="utf-8")
            self.assertIn("RuntimeError: boom", text)
            self.assertTrue((run_dir / "controller_fatal_error.json").exists())


if __name__ == "__main__":
    unittest.main()
