"""T5/T7 Webots regression reproductions without a Webots installation."""
from __future__ import annotations
import sys
import unittest
import json
from pathlib import Path
from math import pi

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers'/'project_starter'))
from cautious_navigation import CautiousNavigationGate
from occupancy_grid import OccupancyGrid
from temporary_obstacles import TemporaryObstacleLayer
from planning import SUCCESS, NO_PATH, plan_world_path, remaining_route_is_clear
from odometry import Pose2D


class GateTests(unittest.TestCase):
    @staticmethod
    def diag(**kwargs):
        return dict(recovery_active=True,recovery_count=1,recovery_translation_m=.9,
                    recovery_observation_count=15,measurement_score=.96,
                    position_spread_m=.03,heading_spread_rad=.05,
                    dominant_position_spread_m=.09,dominant_heading_spread_rad=.13,
                    dominant_particle_fraction=.98, **kwargs)

    @staticmethod
    def modes(p1=.999, second=.001, pose=None):
        return [(p1, pose or Pose2D(-1.0,1.0,0)),(second, Pose2D(2,2,pi))]

    def test_requires_distinct_translated_observations_not_repeated_ticks(self):
        gate=CautiousNavigationGate(stable_views=5)
        for _ in range(30):
            self.assertFalse(gate.update('LOCALIZING',self.diag(),self.modes()))
        for i in range(16,20):
            gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=i),self.modes())
        self.assertTrue(gate.active)
        self.assertEqual(gate.transition,'entered')
        self.assertFalse(gate.update('TRACKING',self.diag(),self.modes()))
        self.assertEqual(gate.transition,'promoted')

    def test_never_follows_multiple_or_weak_or_untranslated_hypotheses(self):
        gate=CautiousNavigationGate(stable_views=2)
        for i in range(15,30):
            self.assertFalse(gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=i),self.modes(.6,.4)))
        for i in range(15,30):
            self.assertFalse(gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=i,
                                                  recovery_translation_m=.1),self.modes()))
        for i in range(15,30):
            self.assertFalse(gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=i,
                                                  measurement_score=.3),self.modes()))

    def test_dominant_cluster_must_itself_be_compact_and_hold_particles(self):
        for bad in ({'dominant_position_spread_m':.23},
                    {'dominant_heading_spread_rad':.31},
                    {'dominant_particle_fraction':.65}):
            gate=CautiousNavigationGate(stable_views=2)
            d=self.diag()
            d.update(bad)
            for observation in range(15,20):
                self.assertFalse(gate.update('LOCALIZING',dict(d,recovery_observation_count=observation),self.modes()))

    def test_not_cautious_when_only_global_spread_available(self):
        gate=CautiousNavigationGate(stable_views=2)
        d=self.diag()
        for key in ('dominant_position_spread_m','dominant_heading_spread_rad','dominant_particle_fraction'):
            d.pop(key)
        for observation in range(15,20):
            self.assertFalse(gate.update('LOCALIZING',dict(d,recovery_observation_count=observation),self.modes()))

    def test_demotion_on_large_jump_or_ambiguous_new_scan(self):
        gate=CautiousNavigationGate(stable_views=2)
        self.assertFalse(gate.update('LOCALIZING',self.diag(),self.modes()))
        self.assertTrue(gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=16),self.modes()))
        jumped=self.modes(pose=Pose2D(1,1,0))
        self.assertFalse(gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=17),jumped))
        self.assertEqual(gate.transition,'demoted')
        self.assertFalse(gate.update('LOCALIZING',dict(self.diag(),recovery_observation_count=18),self.modes(.5,.5)))


class DynamicGridTests(unittest.TestCase):
    def test_temporary_center_blocker_does_not_erase_entire_mission_routes(self):
        grid=OccupancyGrid.from_files(ROOT/'maps'/'building_map.yaml')
        goals=json.loads((ROOT/'maps'/'waypoints.json').read_text())
        starts=[(-3.2,-2.2)] + [tuple(g['position']) for g in goals['delivery_goals']]
        ends=[tuple(g['position']) for g in goals['delivery_goals']] + [tuple(goals['home']['position'])]
        layer=TemporaryObstacleLayer(confirmation_count=1)
        center=grid.world_to_cell(0.0,0.0)
        layer._active={(center[0]+dr,center[1]+dc):100 for dr in (-1,0,1) for dc in (-1,0,1)}
        statuses=[]
        for start,end in zip(starts,ends):
            planning=layer.build_planning_grid(grid,.2,0,start,
                                               dynamic_inflation_radius_m=.12)
            route,status=plan_world_path(planning,start,end)
            statuses.append(status)
            self.assertEqual(status,SUCCESS)
            self.assertTrue(remaining_route_is_clear(planning,start,route))
            static_grid=grid.inflated(.2)
            # Static-wall 0.20-m safety remains intact.
            for row in range(grid.height):
                for col in range(grid.width):
                    if static_grid.occupied(row,col):
                        self.assertTrue(planning.occupied(row,col))
        self.assertEqual(statuses,[SUCCESS]*4)
        # Previous dynamic 0.20 m inflation would incorrectly close the
        # central passage on two of these legs.
        old=[plan_world_path(layer.build_planning_grid(grid,.2,0,s,
                                  dynamic_inflation_radius_m=.20),s,e)[1]
             for s,e in zip(starts,ends)]
        self.assertIn(NO_PATH,old)

    def test_mapped_wall_hits_not_registered_as_dynamic_obstacles(self):
        grid=OccupancyGrid([[0]*50 for _ in range(50)],.1,0,0)
        wall=grid.world_to_cell(2.05,1.5)
        for r in range(grid.height):
            grid.cells[r][wall[1]]=100
        pose=Pose2D(.5,1.5,0)
        layer=TemporaryObstacleLayer(confirmation_count=2)
        # Static range is ~1.5m, apparent hit at 1.35 is too similar to
        # justify confirming a new obstacle.
        for t in (.0,.1,.2):
            layer.observe([(1.37,0)],pose,grid,t)
        self.assertEqual(layer.active_count(.2),0)
        # A clearly closer box surface *does* confirm.
        for t in (.3,.4,.5):
            layer.observe([(.65,0)],pose,grid,t)
        self.assertEqual(layer.active_count(.5),1)
        self.assertFalse(grid.world_occupied(1.15,1.5))

if __name__=='__main__':unittest.main()

class CautiousRuntimeTests(unittest.TestCase):
    def test_cautious_route_wiring_without_marking_untrusted_goal_reached(self):
        import csv, importlib.util, tempfile, types
        from unittest.mock import patch
        from tests.test_task67_merge_integration import FakeRobot, FakeLocalizer

        class SyntheticRecovery(FakeLocalizer):
            """Only tests controller transitions, not simulated LiDAR geometry."""
            def __init__(self,*a,**kw):
                super().__init__(*a,**kw)
                self.samples=0
            def update(self,*a,**kw):
                self.samples+=1
                return self.position
            def get_state(self):
                return 'TRACKING' if self.samples == 1 else ('LOST' if self.samples == 2 else 'LOCALIZING')
            def get_debug_diagnostics(self):
                return dict(recovery_active=self.samples>=2, recovery_count=1,
                            recovery_translation_m=.8,recovery_observation_count=max(0,self.samples-1),
                            measurement_score=.97,position_spread_m=.304,heading_spread_rad=.208,
                            dominant_position_spread_m=.09,dominant_heading_spread_rad=.12,
                            dominant_particle_fraction=.99)
            def get_recovery_hypotheses(self):
                if self.samples < 3: return []
                return [(0.9999,self.position),(.0001, Pose2D(2.5,2.4,pi))]
            def get_confidence(self): return .96

        path=ROOT/'controllers'/'project_starter'/'project_starter.py'
        spec=importlib.util.spec_from_file_location('cautious_runtime_smoke',path)
        module=importlib.util.module_from_spec(spec)
        def long_run_step(robot, dt):
            robot.steps+=1
            return 0 if robot.steps <= 30 else -1
        # A valid simulated scan keeps the cautious controller's forward
        # safety layer supplied while fake wheel odometry stays stationary.
        class Point:
            x=1.0; y=0.0; z=0.0
        def get_scan(_): return [Point() for _ in range(10)]
        with patch.dict(sys.modules,{'controller':types.SimpleNamespace(Robot=FakeRobot)}):
            spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as folder:
            run=Path(folder)/'run';run.mkdir()
            with patch.dict('os.environ', {'CMPE185_MAPPING_MODE': 'off'}), \
                 patch.object(FakeRobot,'step',long_run_step), \
                 patch.object(module,'create_run_directory',return_value=run), \
                 patch.object(module,'StudentLocalizer',SyntheticRecovery), \
                 patch.object(module,'Robot',FakeRobot), \
                 patch.object(module.DisplayVisualizer,'draw',return_value=None), \
                 patch.object(module,'lidar_points_in_robot_frame',return_value=[(1.0,0.0)]*10):
                module.main()
            with (run/'student.csv').open(newline='', encoding='utf-8') as handle:
                rows=list(csv.DictReader(handle))
            events=[r['event'] for r in rows if r['event']]
            self.assertIn('CAUTIOUS_NAVIGATION_STARTED',events)
            self.assertNotIn('LOCALIZATION_RECOVERED',events)
            self.assertNotIn('GOAL_REACHED',events)
            modes={r['navigation_mode'] for r in rows if r['navigation_mode']}
            self.assertIn('CAUTIOUS',modes)
            telem=FakeRobot.created.devices['emitter'].sent
            self.assertTrue(any(t['controller_state'].startswith('cautious_') for t in telem),
                            [t['controller_state'] for t in telem[-10:]])
            self.assertTrue((run/'mcl.csv').exists())


class RecoveryBudgetTests(unittest.TestCase):
    def test_cautious_pause_and_resume_keeps_exploration_budget(self):
        from active_exploration import ActiveExplorationPlanner, ActiveLocalizationRecoveryMotion
        from navigation import LocalizationRecoveryMotion
        fixed=LocalizationRecoveryMotion(
            turn_speed=.35, forward_speed=.045, translation_steps=120,
            translation_bursts=2,sensing_steps=90,avoidance_distance=.15,
            maximum_cycles=12,
        )
        recovery=ActiveLocalizationRecoveryMotion(
            fixed,ActiveExplorationPlanner(),time_step_s=.032,maximum_actions=24
        )
        recovery.start()
        recovery.decision_count=17
        recovery.action_count=8
        recovery.pause()
        self.assertFalse(recovery.active)
        self.assertTrue(recovery.resume())
        self.assertTrue(recovery.active)
        self.assertEqual(recovery.decision_count,17)
        self.assertEqual(recovery.action_count,8)
        recovery.pause()
        recovery.decision_count=24
        self.assertFalse(recovery.resume())
        self.assertIn('movement budget',recovery.stop_reason)
