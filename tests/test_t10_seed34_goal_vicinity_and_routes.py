"""Nov 30 seed 3/4 targeted checks; no Supervisor truth in robot logic."""
import sys
import unittest
from pathlib import Path
from math import hypot
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers'/'project_starter'))
from odometry import Pose2D
from cautious_navigation import CautiousNavigationGate, advance_intermediate_goal_if_ready
from route_manager import RouteManager
from occupancy_grid import OccupancyGrid
from temporary_obstacles import TemporaryObstacleLayer
from planning import remaining_route_length, remaining_route_is_clear


def evidence(score, n=200, *, global_start=True, proximity=0.20):
    return {
      'recovery_count':1,'recovery_active':True,
      'recovery_initial_global_start':global_start,
      'recovery_evidence_ready':True,
      'recovery_translation_m':7.3,'recovery_observation_count':n,
      'recovery_competitor_score_margin':0.027,
      'measurement_score':score,
      'top_hypothesis_probability':1.,
      'dominant_particle_fraction':.995,
      'dominant_position_spread_m':.107,
      'dominant_heading_spread_rad':.12,
      'cautious_nearest_goal_distance_m':proximity,
      'cautious_current_goal_distance_m':proximity,
    }


class GoalVicinityBridgeTests(unittest.TestCase):
    def seed3_gate(self):
        g=CautiousNavigationGate(stable_views=1)
        p=Pose2D(-3.0,1.90,0.78)
        d=evidence(.89,n=195)
        self.assertTrue(g.update('LOCALIZING',d,[(1.,p)],odometry_pose=p))
        return g,p

    def test_distinct_scan_grace_carries_stable_seed3_into_goal_a(self):
        g,pose=self.seed3_gate()
        for n in range(196,208):
            d=evidence(.52,n=n,proximity=.23)
            self.assertTrue(g.update('LOCALIZING',d,[(1.,pose)],odometry_pose=pose))
            self.assertTrue(g.last_goal_vicinity_grace)
        goal_pose=Pose2D(-3.165,2.145,0.78)
        d=evidence(.52,n=207,proximity=hypot(goal_pose.x+3.2,goal_pose.y-2.2))
        d['cautious_goal_vicinity_grace']=True
        manager=RouteManager([(-3.2,2.2),(1.3,2.2), (3.2,-2.2),(-3.2,-2.2)],goal_tolerance=.10)
        self.assertTrue(advance_intermediate_goal_if_ready(
            manager,goal_pose,localization_ready=True,mcl_state='LOCALIZING',
            cautious_active=True,initialization_mode='global_free_space',
            diagnostics=d,number_of_goals=4))
        self.assertEqual(manager.active_goal_index,1)
        self.assertTrue(g.active)

    def test_weak_scan_bridge_expires_without_good_observations(self):
        g,p=self.seed3_gate()
        for n in range(196,216):
            self.assertTrue(g.update('LOCALIZING',evidence(.52,n=n),[(1.,p)],odometry_pose=p))
        self.assertFalse(g.update('LOCALIZING',evidence(.52,n=216),[(1.,p)],odometry_pose=p))
        self.assertEqual(g.transition,'demoted')

    def test_cannot_bridge_away_from_goals_or_kidnapped_or_bad_scan(self):
        for kw in ({'proximity':.6}, {'global_start':False}, {}):
            g,p=self.seed3_gate()
            opts=dict(kw)
            score=.42 if not kw else .52
            # The original generic near-threshold grace allows two scans;
            # a disallowed case must not receive the NEW extended bridge.
            for n in (196,197,198):
                d=evidence(score,n=n,**opts)
                active=g.update('LOCALIZING',d,[(1.,p)],odometry_pose=p)
                self.assertFalse(g.last_goal_vicinity_grace)
            self.assertFalse(active)
        mgr=RouteManager([(-3.2,2.2),(1.3,2.2)],goal_tolerance=.10)
        p=Pose2D(-3.18,2.17,0.)
        d=evidence(.52,n=210,proximity=.04,global_start=False)
        d['cautious_goal_vicinity_grace']=True
        self.assertFalse(advance_intermediate_goal_if_ready(mgr,p,
             localization_ready=True,mcl_state='LOCALIZING',cautious_active=True,
             initialization_mode='nominal',diagnostics=d,number_of_goals=2))

    def test_goal_scan_exception_only_with_current_goal_proximity(self):
        mgr=RouteManager([(-3.2,2.2),(1.3,2.2)],goal_tolerance=.10)
        p=Pose2D(-3.17,2.16,0.)
        d=evidence(.52,n=210,proximity=.5)
        d['cautious_goal_vicinity_grace']=True
        self.assertFalse(advance_intermediate_goal_if_ready(mgr,p,
             localization_ready=True,mcl_state='LOCALIZING',cautious_active=True,
             initialization_mode='global_free_space',diagnostics=d,number_of_goals=2))


class SafeRoutePreferenceTests(unittest.TestCase):
    def test_shorter_upper_passage_can_be_selected_without_hardcoded_waypoints(self):
        import types
        sys.modules.setdefault('controller',types.SimpleNamespace(Robot=object))
        from project_starter import plan_adaptive_route
        grid=OccupancyGrid.from_files(ROOT/'maps'/'building_map_fine.yaml')
        layer=TemporaryObstacleLayer()
        for start,goal,expected_clearance in (
                ((-3.2,2.2),(1.3,2.2),.10),
                ((3.2,-2.2),(-3.2,-2.2),.20)):
            route,status,clearance,planning=plan_adaptive_route(
                grid,layer,start,goal,nominal_clearance_m=.20,
                narrow_clearance_m=.10,dynamic_clearance_m=.08,
                time_s=0.,minimum_saving_m=.20)
            self.assertEqual(status,'SUCCESS')
            self.assertAlmostEqual(clearance,expected_clearance)
            self.assertTrue(remaining_route_is_clear(planning,start,route,0))
            self.assertGreater(len(route),2)
