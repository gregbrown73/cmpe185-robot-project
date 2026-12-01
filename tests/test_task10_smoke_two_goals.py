"""Quick smoke two-goal semantics and durable Webots stop evidence."""
import importlib.util
import io
import json
import os
import subprocess
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from run_task10_matrix import (build_plan, quick_plan, validate_plan,
                               smoke_outcome, run_one)


def fixture_class():
    stub = types.ModuleType('controller')
    stub.Keyboard = type('Keyboard', (), {})
    stub.Supervisor = type('Supervisor', (), {})
    path = ROOT / 'tests' / 'webots' / 'evaluation_supervisor_task1.py'
    spec = importlib.util.spec_from_file_location('smoke_supervisor_fixture_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {'controller': stub}):
        spec.loader.exec_module(module)
    return module.EvaluationSupervisor


class TwoGoalSmokeTest(unittest.TestCase):
    def test_seven_smokes_stop_after_ab_while_official_still_four(self):
        cases = quick_plan()
        self.assertEqual(len(cases), 7)
        self.assertTrue(all(case['smoke_goal_target'] == 2 for case in cases))
        self.assertTrue(validate_plan(cases))
        full = build_plan(methods=('odometry_baseline', 'full_student_method', 'slam'))
        self.assertEqual(len(full), 50)
        self.assertTrue(all(case.get('smoke_goal_target', 4) == 4 for case in full))
        self.assertTrue(validate_plan(full, official=True))
        with self.assertRaisesRegex(ValueError, 'invalid goal target'):
            validate_plan(cases, official=True)

    def test_smoke_score_requires_two_ordered_truth_goals(self):
        metric = dict(case_id='nominal_t01_slam', goals_reached=2, run_dir='/missing')
        case = dict(scenario='nominal', method='slam', smoke_goal_target=2)
        self.assertEqual(smoke_outcome(metric, case, {}, [])['passed'], 1)
        metric['goals_reached'] = 1
        self.assertEqual(smoke_outcome(metric, case, {}, [])['passed'], 0)
        metric['goals_reached'] = 3
        case['scenario'] = 'blocked_route'
        self.assertEqual(smoke_outcome(metric, case, {}, [])['passed'], 0)
        self.assertEqual(smoke_outcome(metric, case, {}, [dict(auto_blocker_state='placed')])['passed'], 1)
        case['scenario'] = 'kidnapped_robot'
        self.assertEqual(smoke_outcome(metric, case, {}, [])['passed'], 0)
        self.assertEqual(smoke_outcome(metric, case, {'actual_kidnap_time_s': 25.0}, [])['passed'], 1)

    def test_supervisor_two_goal_exit_and_four_goal_guard(self):
        cls = fixture_class()
        obj = object.__new__(cls)
        obj.auto_scenario = 'nominal'
        obj.supervisor = Mock()
        obj.supervisor.getTime.return_value = 100.0
        obj.goals_reached = 2
        obj.required_goals = [1, 2, 3, 4]
        obj.latest_telemetry = dict(mission_complete=False)
        obj.auto_goal_target = 2
        obj.auto_duration_s = 240.0
        obj.auto_stall_s = 95.0
        obj.auto_stall_distance_m = 0.15
        obj.auto_gt_complete_since = None
        obj.auto_exhausted_since = None
        obj.auto_exhausted_grace_s = 5.0
        obj.auto_last_progress_position = (0, 0)
        obj.auto_last_progress_time = 90
        obj.auto_last_progress_goal = 1
        obj.ground_truth_pose = Mock(return_value=(0, 0, 0))
        obj.end_automated_run = Mock(return_value=True)
        self.assertTrue(obj.process_automated_scenario())
        obj.end_automated_run.assert_called_once_with('smoke_goals_reached')
        obj.end_automated_run.reset_mock()
        obj.auto_goal_target = 4
        self.assertFalse(obj.process_automated_scenario())
        obj.end_automated_run.assert_not_called()
        obj.goals_reached = 4
        obj.latest_telemetry['mission_complete'] = True
        self.assertTrue(obj.process_automated_scenario())
        obj.end_automated_run.assert_called_once_with('mission_complete')

    def test_terminal_localization_exhaustion_ends_unattended_trial(self):
        cls = fixture_class()
        obj = object.__new__(cls)
        obj.auto_scenario = 'uncertain_start'
        obj.supervisor = Mock()
        obj.supervisor.getTime.side_effect = [110.0, 115.1]
        obj.goals_reached = 0
        obj.required_goals = [1, 2, 3, 4]
        obj.latest_telemetry = dict(controller_state='localization_active_exhausted')
        obj.auto_goal_target = 2
        obj.auto_duration_s = 240.0
        obj.auto_stall_s = 95.0
        obj.auto_stall_distance_m = 0.15
        obj.auto_gt_complete_since = None
        obj.auto_exhausted_since = None
        obj.auto_exhausted_grace_s = 5.0
        obj.auto_last_progress_position = (0, 0)
        obj.auto_last_progress_time = 105.0
        obj.auto_last_progress_goal = 0
        obj.ground_truth_pose = Mock(return_value=(0, 0, 0))
        obj.end_automated_run = Mock(return_value=True)
        self.assertFalse(obj.process_automated_scenario())
        self.assertTrue(obj.process_automated_scenario())
        obj.end_automated_run.assert_called_once_with('localization_exhausted')


    def test_active_localization_does_not_trigger_navigation_stall(self):
        cls = fixture_class()
        obj = object.__new__(cls)
        obj.auto_scenario = 'kidnap'
        obj.supervisor = Mock()
        obj.supervisor.getTime.return_value = 130.0
        obj.goals_reached = 0
        obj.required_goals = [1, 2, 3, 4]
        obj.latest_telemetry = dict(controller_state='localization_active_turn')
        obj.auto_goal_target = 2
        obj.auto_duration_s = 240.0
        obj.auto_stall_s = 95.0
        obj.auto_stall_distance_m = 0.15
        obj.auto_gt_complete_since = None
        obj.auto_exhausted_since = None
        obj.auto_exhausted_grace_s = 5.0
        obj.auto_last_progress_position = (0, 0)
        obj.auto_last_progress_time = 32.0
        obj.auto_last_progress_goal = 0
        obj.auto_previous_controller_state = 'localization_active_turn'
        obj.auto_action_done = True
        obj.auto_blocker_placement_done = False
        obj.auto_blocker_release_done = False
        obj.ground_truth_pose = Mock(return_value=(0, 0, 0))
        obj.end_automated_run = Mock(return_value=True)
        self.assertFalse(obj.process_automated_scenario())
        obj.end_automated_run.assert_not_called()
        self.assertEqual(obj.auto_last_progress_time, 130.0)

    def test_recovery_exit_resets_stall_window_before_route_resume(self):
        cls = fixture_class()
        obj = object.__new__(cls)
        obj.auto_scenario = 'kidnap'
        obj.supervisor = Mock()
        obj.supervisor.getTime.return_value = 129.6
        obj.goals_reached = 0
        obj.required_goals = [1, 2, 3, 4]
        obj.latest_telemetry = dict(controller_state='waiting_for_blocked_route_retry')
        obj.auto_goal_target = 2
        obj.auto_duration_s = 240.0
        obj.auto_stall_s = 95.0
        obj.auto_stall_distance_m = 0.15
        obj.auto_gt_complete_since = None
        obj.auto_exhausted_since = None
        obj.auto_exhausted_grace_s = 5.0
        obj.auto_last_progress_position = (0, 0)
        obj.auto_last_progress_time = 32.0
        obj.auto_last_progress_goal = 0
        obj.auto_previous_controller_state = 'localization_active_turn'
        obj.auto_action_done = True
        obj.auto_blocker_placement_done = False
        obj.auto_blocker_release_done = False
        obj.ground_truth_pose = Mock(return_value=(1.0, 1.0, 0))
        obj.end_automated_run = Mock(return_value=True)
        self.assertFalse(obj.process_automated_scenario())
        obj.end_automated_run.assert_not_called()
        self.assertEqual(obj.auto_last_progress_time, 129.6)
        self.assertEqual(obj.auto_last_progress_position, (1.0, 1.0))

    def test_stale_moving_controller_telemetry_triggers_dead_watchdog(self):
        cls = fixture_class()
        obj = object.__new__(cls)
        obj.auto_scenario = 'uncertain_start'
        obj.supervisor = Mock()
        obj.supervisor.getTime.return_value = 50.5
        obj.last_telemetry_receive_time = 48.0
        obj.controller_telemetry_timeout_s = 2.0
        obj.latest_telemetry = dict(left_wheel_speed=2.0, right_wheel_speed=2.0)
        obj.goals_reached = 0
        obj.required_goals = [1, 2, 3, 4]
        obj.auto_goal_target = 2
        obj.auto_duration_s = 480.0
        obj.auto_stall_s = 210.0
        obj.auto_stall_distance_m = 0.15
        obj.auto_gt_complete_since = None
        obj.auto_exhausted_since = None
        obj.auto_exhausted_grace_s = 5.0
        obj.auto_last_progress_position = (0, 0)
        obj.auto_last_progress_time = 40.0
        obj.auto_last_progress_goal = 0
        obj.auto_blocker_placement_done = False
        obj.auto_blocker_release_done = False
        obj.auto_action_done = True
        obj.ground_truth_pose = Mock(return_value=(0, 0, 0))
        obj.end_automated_run = Mock(return_value=True)
        self.assertTrue(obj.process_automated_scenario())
        obj.end_automated_run.assert_called_once_with('controller_dead')

    def test_runner_recovers_stop_record_with_no_console_marker(self):
        # Reproduce Windows Webots: quit succeeds but the final stdout
        # [T10-STOP] message never gets forwarded to the host process.
        import run_task10_matrix as matrix
        real_popen = subprocess.Popen
        fake_source = """import json, os
from pathlib import Path
root = Path.cwd()
folder = root / 'results' / ('run_test_smoke_marker_' + str(os.getpid()))
folder.mkdir(parents=True, exist_ok=True)
(folder / 'student.manifest.json').write_text('{}')
(folder / 'evaluation.csv').write_text(
 'time_s,goals_reached_ground_truth,auto_scenario,auto_blocker_state\\n'
 '130,2,nominal,original\\n')
(folder / 'task10_stop.json').write_text(json.dumps(dict(reason='smoke_goals_reached', time_s=130.0, goals_reached=2, goal_target=2)))
"""
        with tempfile.TemporaryDirectory() as tmp:
            script = Path(tmp) / 'fake_webots.py'
            script.write_text(fake_source, encoding='utf-8')
            suite = Path(tmp) / 'suite'
            suite.mkdir()
            case = quick_plan()[0]
            def spawn(_args, **kwargs):
                return real_popen([sys.executable, str(script)], **kwargs)
            try:
                with patch.object(matrix.subprocess, 'Popen', side_effect=spawn):
                    record = run_one('FAKE_WEBOTS', case, suite, wallclock_limit_s=10)
                self.assertEqual(record['webots_exit_code'], 0)
                self.assertEqual(record['stop_reason'], 'smoke_goals_reached')
                self.assertEqual(record['stop_source'], 'supervisor_json')
                self.assertEqual(record['stop_goals_reached'], 2)
                self.assertTrue((suite / 'nominal_t01_full_student_method' / 'record.json').exists())
            finally:
                import shutil
                for folder in (ROOT / 'results').glob('run_test_smoke_marker_*'):
                    shutil.rmtree(folder, ignore_errors=True)

    def test_supervisor_saves_stop_json_before_quitting(self):
        cls = fixture_class()
        with tempfile.TemporaryDirectory() as tmp:
            obj = object.__new__(cls)
            obj.supervisor = Mock()
            obj.supervisor.getTime.return_value = 132.4
            obj.goals_reached = 2
            obj.auto_goal_target = 2
            obj.auto_scenario = 'nominal'
            obj.auto_action_done = False
            obj.auto_blocker_placement_done = False
            obj.auto_actual_kidnap_time_s = None
            obj.latest_telemetry = {}
            obj.run_directory = Path(tmp)
            obj.log_writer = Mock()
            obj.log_handle = io.StringIO()
            obj.ground_truth_pose = Mock(return_value=(0, 0, 0))
            obj.detect_non_floor_contact = Mock(return_value=False)
            obj.write_log_row = Mock()
            self.assertTrue(obj.end_automated_run('smoke_goals_reached'))
            marker = json.loads((Path(tmp) / 'task10_stop.json').read_text(encoding='utf-8'))
            self.assertEqual(marker['reason'], 'smoke_goals_reached')
            self.assertEqual(marker['goals_reached'], 2)
            self.assertEqual(marker['goal_target'], 2)
            obj.supervisor.simulationQuit.assert_called_once_with(0)


if __name__ == '__main__':
    unittest.main()
