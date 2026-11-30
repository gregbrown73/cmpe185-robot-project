"""Default double-click Webots world uses SLAM, without changing T10 isolation."""
from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import launch_mapping_demo


class DefaultInteractiveSLAMTests(unittest.TestCase):
    def test_project_default_starts_slam_with_popup(self):
        cfg = json.loads((ROOT / 'config' / 'project_config.json').read_text())
        self.assertEqual(cfg['mapping']['mode'], 'slam')
        self.assertTrue(cfg['mapping']['popup_enabled'])
        self.assertEqual(cfg['experiment']['method'], 'full_student_method')

    def test_demo_launcher_without_mode_starts_slam_with_popup(self):
        # Use an existing file for the mock executable; no Webots instance opens.
        with patch.object(launch_mapping_demo, 'default_webots', return_value=Path(__file__)), \
                patch.object(launch_mapping_demo.subprocess, 'Popen') as spawn:
            result = launch_mapping_demo.main([])
        self.assertEqual(result, 0)
        cmd = spawn.call_args.args[0]
        self.assertIn('--mode=fast', cmd)
        env = spawn.call_args.kwargs['env']
        self.assertEqual(env['CMPE185_MAPPING_MODE'], 'slam')
        self.assertEqual(env['CMPE185_MAPPING_WINDOW'], '1')

    def test_t10_runner_retains_explicit_mode_and_popup_isolation(self):
        runner = (ROOT / 'tools' / 'run_task10_matrix.py').read_text()
        self.assertIn("'CMPE185_MAPPING_MODE': 'slam' if case['method'] == 'slam' else 'off'", runner)
        self.assertIn("'CMPE185_MAPPING_WINDOW': '0'", runner)


if __name__ == '__main__':
    unittest.main()
