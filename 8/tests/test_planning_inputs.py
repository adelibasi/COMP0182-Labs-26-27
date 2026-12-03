"""Connect MAS-6-shaped inputs to the Lab 8 planner without ROS."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from exercises.supplied import costmap
from exercises.supplied.constraints import VertexConstraint
from exercises.supplied.grid import Grid
from exercises.supplied.planner_api import plan_agent

from tests.test_costmap import snapshot


def pose(x, y):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="map"),
        pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)),
    )


class PlanningInputTests(unittest.TestCase):
    def setUp(self):
        source = snapshot([(11, 16, 87), (20, 18, 254), (3, 3, 255)])
        other = snapshot([(7, 8, 254), (15, 12, 254)])
        other.metadata.origin.position.x += 0.05
        # A native Costmap has no teaching-fixture connectivity override.
        del source.allow_diagonals, other.allow_diagonals
        self.inputs = {
            "B": (other, pose(-0.925, 2.875), pose(-0.875, 2.875)),
            "A": (source, pose(-1.325, 2.675), pose(-1.275, 2.675)),
        }

    def plan(self, planner, source="A", **options):
        return costmap.plan_from_inputs(
            self.inputs,
            source_robot=source,
            body_radius_m=0.13,
            body_clearance_m=0.02,
            planner=planner,
            **options,
        )

    def test_one_snapshot_for_both_roots_and_a_replan(self):
        source = self.inputs["A"][0]
        snapshots = []

        def low_level(
            *,
            nav2_cost_map,
            start_point,
            goal_point,
            vertex_constraints,
            edge_constraints,
        ):
            snapshots.append(nav2_cost_map)
            if vertex_constraints:
                return [start_point, start_point, goal_point]
            return [start_point, goal_point]

        def planner(*, nav2_cost_map, starts, goals, low_level, max_expansions):
            self.assertEqual(starts, {"A": (8, 8), "B": (16, 12)})
            self.assertEqual(goals, {"A": (9, 8), "B": (17, 12)})
            self.assertEqual(max_expansions, 17)
            self.assertEqual(nav2_cost_map.metadata, source.metadata)
            self.assertEqual(nav2_cost_map.header, source.header)
            # A later observation must not affect this invocation's replans.
            source.data[8 * 27 + 8] = 254
            source.metadata.origin.position.x = 100.0
            self.inputs["B"][1].pose.position.x = 100.0
            grid = Grid.from_costmap(nav2_cost_map)
            self.assertEqual(grid.map_to_cell((-1.325, 2.675)), starts["A"])
            self.assertEqual(
                [grid.cost(c) for c in ((11, 16), (20, 18), (3, 3))], [87, 254, 255]
            )
            paths = {}
            for name in starts:
                paths[name] = plan_agent(
                    low_level, nav2_cost_map, grid, starts[name], goals[name]
                )
            paths["A"] = plan_agent(
                low_level,
                nav2_cost_map,
                grid,
                starts["A"],
                goals["A"],
                vertices=(VertexConstraint(goals["A"], 1),),
            )
            self.assertTrue(all(snapshot is nav2_cost_map for snapshot in snapshots))
            return paths

        with patch.object(
            costmap, "prepare_costmap", wraps=costmap.prepare_costmap
        ) as prepare:
            paths = self.plan(planner, low_level=low_level, max_expansions=17)
            prepare.assert_called_once_with(
                source, body_radius_m=0.13, body_clearance_m=0.02, planning_factor=1
            )
        self.assertEqual(
            paths, {"A": [(8, 8), (8, 8), (9, 8)], "B": [(16, 12), (17, 12)]}
        )
        self.assertEqual(len(snapshots), 3)
        self.assertIsNot(snapshots[0], source)

    def test_factor_two_converts_all_endpoints_and_rejects_a_blocked_block(self):
        source = snapshot([(19, 13, 253)], width=28, height=26)
        start_a = self.inputs["A"][1]
        other, start_b, _ = self.inputs["B"]
        self.inputs["A"] = (source, start_a, start_b)
        self.inputs["B"] = (other, start_b, start_a)
        planner = Mock()
        self.plan(planner, planning_factor=2)
        planned = planner.call_args.kwargs
        self.assertEqual(planned["starts"], {"A": (4, 4), "B": (8, 6)})
        self.assertEqual(planned["goals"], {"A": (8, 6), "B": (4, 4)})

        # Native (18, 12) shares a 2×2 block with inflated (19, 13).
        self.inputs["B"] = (other, pose(-0.825, 2.875), start_a)
        self.plan(planner, planning_factor=1)
        self.assertEqual(planner.call_args.kwargs["starts"]["B"], (18, 12))
        planner.reset_mock()
        with self.assertRaisesRegex(ValueError, r"B start \(9, 6\).*blocked.*253"):
            self.plan(planner, planning_factor=2)
        planner.assert_not_called()

    def test_missing_source_and_blocked_on_alternative_source(self):
        planner = Mock()
        with self.assertRaisesRegex(ValueError, "source robot 'missing'"):
            self.plan(planner, source="missing")
        with self.assertRaisesRegex(
            ValueError, r"B start \(15, 12\).*blocked on B.*254"
        ):
            self.plan(planner, source="B")
        planner.assert_not_called()

    def test_new_invocation_observes_updated_costs(self):
        planner = Mock()
        self.plan(planner)
        self.inputs["A"][0].data[8 * 27 + 8] = 254
        with self.assertRaisesRegex(ValueError, r"A start \(8, 8\).*blocked on A.*254"):
            self.plan(planner)
        planner.assert_called_once()

    def test_frozen_survey_with_later_robot_poses(self):
        box = (20, 18, 254)
        survey = snapshot([box])
        with_peer = snapshot([box, (15, 13, 254), (15, 12, 253)])
        _, start_a, goal_a = self.inputs["A"]
        map_b, _, goal_b = self.inputs["B"]
        self.inputs["A"] = (survey, start_a, goal_a)
        self.inputs["B"] = (map_b, pose(-0.975, 2.875), goal_b)

        planner = Mock()
        self.plan(planner)
        planned = planner.call_args.kwargs
        self.assertEqual(planned["starts"], {"A": (8, 8), "B": (15, 12)})
        prepared = Grid.from_costmap(planned["nav2_cost_map"])
        self.assertEqual(prepared.cost((20, 18)), 254)

        self.inputs["A"] = (with_peer, start_a, goal_a)
        with self.assertRaisesRegex(
            ValueError, r"B start \(15, 12\).*blocked on A.*253"
        ):
            self.plan(planner)
        planner.assert_called_once()
        self.assertEqual(Grid.from_costmap(with_peer).cost((20, 18)), 254)

    def test_frames(self):
        planner = Mock()
        for name, index, role in (
            ("A", 0, "global costmap"),
            ("B", 1, "start"),
            ("A", 2, "goal"),
        ):
            header = self.inputs[name][index].header
            with (
                self.subTest(name=name, role=role),
                patch.object(header, "frame_id", "odom"),
                self.assertRaisesRegex(ValueError, f"{name} {role}.*map frame"),
            ):
                self.plan(planner)
        planner.assert_not_called()

    def test_goal_blocked_by_clearance_or_outside_map(self):
        planner = Mock()
        goal = self.inputs["B"][2].pose.position
        goal.x, goal.y = -0.775, 3.175  # (19,18), beside the lethal cell at (20,18).
        with self.assertRaisesRegex(
            ValueError, r"B goal \(19, 18\).*blocked on A.*253"
        ):
            self.plan(planner)
        goal.x = -2.0
        with self.assertRaisesRegex(ValueError, "B goal: Point outside grid in map"):
            self.plan(planner)
        planner.assert_not_called()
