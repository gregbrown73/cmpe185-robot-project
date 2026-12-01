"""Controlled replay of the latest seed-3/4 uncertain-start failure mechanisms.

Ground-truth values here generate *synthetic test scans only*, never enter
production MCL/route code or the experiment Supervisor.
"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from cautious_navigation import (ExhaustedRouteGoalHandoff,
    provisional_goal_blockers, provisional_goal_advance_allowed)
from route_manager import RouteManager
from odometry import Pose2D
from occupancy_grid import OccupancyGrid
from temporary_obstacles import TemporaryObstacleLayer


class LatestLiveFailureReplays(unittest.TestCase):
    @staticmethod
    def seed3_saved_evidence():
        return dict(
            recovery_initial_global_start=True, recovery_active=True,
            recovery_evidence_ready=True, recovery_translation_m=7.606,
            recovery_observation_count=210, recovery_competitor_score_margin=.027,
            top_hypothesis_probability=1., dominant_particle_fraction=.99,
            dominant_position_spread_m=.106, dominant_heading_spread_rad=.107,
            measurement_score=.5730324, cautious_current_goal_distance_m=.05362,
        )

    def test_seed3_stationary_near_goal_waits_two_seconds_then_advances(self):
        evidence = self.seed3_saved_evidence()
        manager = RouteManager([(-3.2, 2.2), (1.3, 2.2),
                                (3.2,-2.2), (-3.2,-2.2)], goal_tolerance=.06)
        pose = Pose2D(-3.187,2.148,1.859)
        # Ordinary immediate goal advancement still requires stronger scans.
        self.assertFalse(provisional_goal_advance_allowed(
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='global_free_space', diagnostics=evidence,
            has_next_goal=True))
        latch=ExhaustedRouteGoalHandoff(hold_s=2.)
        kwargs=dict(mcl_state='LOCALIZING',cautious_active=True,
                    initialization_mode='global_free_space',diagnostics=evidence,
                    number_of_goals=4)
        self.assertFalse(latch.update(manager,pose,now_s=90.,**kwargs))
        self.assertFalse(latch.update(manager,pose,now_s=91.,**kwargs))
        self.assertTrue(latch.update(manager,pose,now_s=92.1,**kwargs))
        self.assertEqual(manager.active_goal_index,1)

    def test_goal_exception_not_for_ambiguous_or_kidnapped_states(self):
        for change in (
            {'recovery_competitor_score_margin':.004},
            {'dominant_position_spread_m':.25},
            {'measurement_score':.35},
            {'recovery_translation_m':.4},
            {'recovery_initial_global_start':False},
            {'cautious_current_goal_distance_m':.4},
        ):
            evidence=self.seed3_saved_evidence();evidence.update(change)
            blockers=provisional_goal_blockers(
                mcl_state='LOCALIZING', cautious_active=True,
                initialization_mode='global_free_space', diagnostics=evidence,
                has_next_goal=True, held_at_goal=True)
            self.assertTrue(blockers, change)

    @staticmethod
    def synthetic_scan(grid, pose, *, red=False):
        x,y,heading=pose; scan=[]
        for beam in range(180):
            local_angle=-math.pi+2*math.pi*beam/180
            world_angle=heading+local_angle
            dx,dy=math.cos(world_angle),math.sin(world_angle)
            r=.06
            while r<4.:
                wx,wy=x+r*dx,y+r*dy
                if (grid.world_occupied(wx,wy) or
                        (red and abs(wx)<.225 and abs(wy)<.225)):
                    scan.append((r*math.cos(local_angle),r*math.sin(local_angle)))
                    break
                r+=.025
        return scan

    def test_seed4_wall_ghost_suppressed_without_losing_red_blocker(self):
        grid=OccupancyGrid.from_files(ROOT / 'maps/building_map_fine.yaml')
        def observed(true, estimated, red, yaw_guard):
            layer=TemporaryObstacleLayer(
                confirmation_count=3,ttl_s=5., wall_exclusion_base_m=.20,
                wall_exclusion_range_fraction=.10,
                extra_static_range_margin_m=.16,
                maximum_observation_range_m=1.60,
                wall_heading_uncertainty_rad=yaw_guard)
            scan=self.synthetic_scan(grid,true,red=red)
            for n in range(4):
                layer.observe(scan,Pose2D(*estimated),grid,n*.032)
            return layer.active_world_points(.128)
        # Heading error from the late seed-4 telemetry: about 0.22 rad.
        true=(-1.281,.439,.089)
        estimated=(-1.418,.468,-.132)
        self.assertTrue(observed(true,estimated,False,0.))
        self.assertEqual([], observed(true,estimated,False,.22))
        # Distinctive red block closer than the static wall is still detected.
        block=observed((-1.48,.39,-.069),(-1.42,.47,-.114),True,.22)
        self.assertGreaterEqual(sum(abs(x)<.5 and abs(y)<.5 for x,y in block),4)

    def test_heading_guard_is_not_enabled_for_original_t7(self):
        self.assertEqual(TemporaryObstacleLayer().wall_heading_uncertainty_rad,0.)

if __name__=='__main__':unittest.main()
