"""Check both Supervisor variants share a controller run folder without Webots."""
from __future__ import annotations

import importlib.util
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


class SupervisorOutputTests(unittest.TestCase):
    def test_supervisors_join_telemetry_run_and_rotate_n_segment(self):
        controller_stub = types.ModuleType("controller")
        controller_stub.Keyboard = type("Keyboard", (), {})
        controller_stub.Supervisor = type("Supervisor", (), {})
        paths = (
            ROOT / "controllers/evaluation_supervisor/evaluation_supervisor.py",
            ROOT / "tests/webots/evaluation_supervisor_task1.py",
        )
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, {"controller": controller_stub}):
            base = Path(tmp)
            valid_id = "run_20261123_011200_123456_p99"
            for index, path in enumerate(paths):
                spec = importlib.util.spec_from_file_location(f"fake_sup_{index}", path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                module.PROJECT_ROOT = base
                sup = module.EvaluationSupervisor.__new__(module.EvaluationSupervisor)
                sup.latest_telemetry = {"run_id": "../../malicious"}
                sup.run_directory = None
                sup.log_handle = None
                sup.log_writer = None
                sup.log_sequence = 0
                sup.bind_run_from_telemetry()
                self.assertIsNone(sup.run_directory)
                sup.latest_telemetry = {"run_id": valid_id}
                sup.bind_run_from_telemetry()
                output = base / "results" / valid_id / "evaluation.csv"
                self.assertEqual(sup.run_directory, output.parent)
                self.assertTrue(output.exists())
                self.assertTrue(output.read_text().startswith("time_s,"))
                # Repeated packets should not truncate the current log.
                sup.bind_run_from_telemetry()
                self.assertEqual(sup.log_sequence, 1)
                sup.start_new_log()
                self.assertTrue((output.parent / "evaluation_02.csv").exists())
                sup.log_handle.close()
                # Remove first version's outputs to allow testing the other.
                for csv in output.parent.glob("evaluation*.csv"):
                    csv.unlink()


if __name__ == "__main__":
    unittest.main()
