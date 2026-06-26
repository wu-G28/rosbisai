import re
import subprocess
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
START_SCRIPT = ROOT / "start.sh"
MAP_YAML = ROOT / "src" / "factory_navigation" / "maps" / "factory_map.yaml"
MAP_PGM = ROOT / "src" / "factory_navigation" / "maps" / "factory_map.pgm"
NAV_PARAMS = ROOT / "src" / "factory_navigation" / "config" / "nav2_params.yaml"
NAV_LAUNCH = ROOT / "src" / "factory_navigation" / "launch" / "navigation.launch.py"
MISSION_CONFIG = ROOT / "src" / "factory_mission" / "config" / "mission_params.yaml"
sys.path.insert(0, str(ROOT / "src" / "factory_mission"))
sys.path.insert(0, str(ROOT / "src" / "factory_bringup"))


def _map_yaml_values():
    text = MAP_YAML.read_text(encoding="utf-8")
    resolution = float(re.search(r"resolution:\s*([0-9.]+)", text).group(1))
    origin = [
        float(value.strip())
        for value in re.search(r"origin:\s*\[([^\]]+)\]", text).group(1).split(",")
    ]
    return resolution, origin


def _read_pgm(path):
    data = path.read_bytes()
    index = 0

    def token():
        nonlocal index
        while index < len(data) and chr(data[index]).isspace():
            index += 1
        if index < len(data) and data[index] == ord("#"):
            while index < len(data) and data[index] not in (10, 13):
                index += 1
            return token()
        start = index
        while index < len(data) and not chr(data[index]).isspace():
            index += 1
        return data[start:index].decode("ascii")

    magic = token()
    width = int(token())
    height = int(token())
    max_value = int(token())
    while index < len(data) and chr(data[index]).isspace():
        index += 1
    raster = data[index:]
    return magic, width, height, max_value, raster


def _value_at(x, y):
    resolution, origin = _map_yaml_values()
    magic, width, height, _max_value, raster = _read_pgm(MAP_PGM)
    if magic != "P5":
        raise AssertionError("factory_map.pgm must be binary PGM P5")
    col = int((x - origin[0]) / resolution)
    row_from_bottom = int((y - origin[1]) / resolution)
    row = height - 1 - row_from_bottom
    if not (0 <= col < width and 0 <= row < height):
        raise AssertionError(f"point {(x, y)} outside map")
    return raster[row * width + col]


class NavigationMapTests(unittest.TestCase):
    def test_static_map_covers_full_factory_world_not_placeholder(self):
        resolution, origin = _map_yaml_values()
        magic, width, height, max_value, raster = _read_pgm(MAP_PGM)

        self.assertEqual(magic, "P5")
        self.assertEqual((width, height), (100, 100))
        self.assertEqual(max_value, 255)
        self.assertEqual(len(raster), width * height)
        self.assertAlmostEqual(resolution, 0.03, places=3)
        self.assertEqual(origin, [-1.5, -1.5, 0.0])

    def test_navigation_launch_bootstraps_map_to_odom_for_deterministic_sim(self):
        launch_text = NAV_LAUNCH.read_text(encoding="utf-8")
        params_text = NAV_PARAMS.read_text(encoding="utf-8")

        self.assertIn("static_transform_publisher", launch_text)
        self.assertIn("map_odom_static_tf", launch_text)
        self.assertIn("static_map_publisher.py", launch_text)
        self.assertIn("factory_static_map_publisher", launch_text)
        self.assertIn('"map", "odom"', launch_text)
        self.assertIn("tf_broadcast: false", params_text)

    def test_static_map_marks_walls_occupied_and_route_points_free(self):
        self.assertLess(_value_at(-0.40, -0.55), 10)
        self.assertLess(_value_at(-0.25, 0.40), 10)
        self.assertLess(_value_at(0.95, 0.40), 10)
        self.assertLess(_value_at(-1.49, 0.00), 10)

        self.assertGreater(_value_at(-0.95, -1.18), 240)
        self.assertGreater(_value_at(-0.95, 0.85), 240)
        self.assertGreater(_value_at(-1.08, -0.45), 240)
        self.assertGreater(_value_at(-0.75, 0.29), 240)
        self.assertGreater(_value_at(-1.08, 1.05), 240)
        self.assertGreater(_value_at(-0.10, 1.12), 240)
        self.assertGreater(_value_at(0.95, 1.12), 240)
        self.assertGreater(_value_at(0.15, 1.12), 240)
        self.assertGreater(_value_at(0.15, 0.85), 240)
        self.assertGreater(_value_at(0.15, 0.95), 240)
        self.assertGreater(_value_at(0.15, 0.40), 240)

    def test_nav2_launch_uses_static_map_params_and_non_composed_nodes_for_debugging(self):
        launch_text = NAV_LAUNCH.read_text(encoding="utf-8")
        params_text = NAV_PARAMS.read_text(encoding="utf-8")

        self.assertIn("bringup_launch.py", launch_text)
        self.assertIn('"use_composition": "False"', launch_text)
        self.assertIn("/tmp/c15_factory_rescue_nav_map", launch_text)
        self.assertIn("_prepare_ascii_map", launch_text)
        self.assertIn("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController", params_text)
        self.assertIn("xy_goal_tolerance: 0.18", params_text)
        self.assertIn("use_collision_detection: false", params_text)
        self.assertIn("inflation_radius: 0.12", params_text)
        self.assertIn("map_server:", params_text)
        self.assertIn("velocity_smoother:", params_text)


class NavEntryCheckTests(unittest.TestCase):
    def test_nav_entry_result_requires_successful_action_and_goal_distance(self):
        from factory_bringup.nav_entry_check import (
            NavEntryCheckResult,
            NavPose2D,
            OdomPoint,
            STATUS_ABORTED,
            STATUS_POSITION_REACHED,
            STATUS_SUCCEEDED,
        )

        start = NavPose2D(-0.95, -1.18, 1.5708)
        goal = NavPose2D(0.15, 0.95, -1.5708)
        passing = NavEntryCheckResult(
            configured_start=start,
            goal=goal,
            first_odom=OdomPoint(-0.95, -1.18),
            end_odom=OdomPoint(0.10, 0.82),
            sample_count=20,
            goal_tolerance=0.30,
            action_status=STATUS_SUCCEEDED,
        )
        too_far = NavEntryCheckResult(
            configured_start=start,
            goal=goal,
            first_odom=OdomPoint(-0.95, -1.18),
            end_odom=OdomPoint(-0.20, 0.50),
            sample_count=20,
            goal_tolerance=0.30,
            action_status=STATUS_SUCCEEDED,
        )
        wrong_start = NavEntryCheckResult(
            configured_start=start,
            goal=goal,
            first_odom=OdomPoint(0.15, 0.95),
            end_odom=OdomPoint(0.10, 0.82),
            sample_count=20,
            goal_tolerance=0.30,
            action_status=STATUS_SUCCEEDED,
        )
        aborted = NavEntryCheckResult(
            configured_start=start,
            goal=goal,
            first_odom=OdomPoint(-0.95, -1.18),
            end_odom=OdomPoint(0.10, 0.82),
            sample_count=20,
            goal_tolerance=0.30,
            action_status=STATUS_ABORTED,
        )
        position_reached = NavEntryCheckResult(
            configured_start=start,
            goal=goal,
            first_odom=OdomPoint(-0.95, -1.18),
            end_odom=OdomPoint(0.05, 0.62),
            sample_count=20,
            goal_tolerance=0.45,
            action_status=STATUS_POSITION_REACHED,
        )

        self.assertTrue(passing.ok)
        self.assertAlmostEqual(passing.distance_from_start, 0.0, places=3)
        self.assertEqual(
            passing.output_line,
            "NAV ENTRY PASS distance_to_goal=0.139m action=SUCCEEDED samples=20",
        )
        self.assertTrue(position_reached.ok)
        self.assertIn("action=POSITION_REACHED", position_reached.output_line)
        self.assertFalse(too_far.ok)
        self.assertFalse(wrong_start.ok)
        self.assertGreater(wrong_start.distance_from_start, wrong_start.start_tolerance)
        self.assertFalse(aborted.ok)

    def test_nav_entry_loads_mission_navigation_goals(self):
        from factory_bringup.nav_entry_check import (
            load_entrance_approach_goals,
            load_navigation_goals,
            load_primary_patrol_goals,
            quaternion_from_yaw,
            status_name,
        )

        start, goal = load_navigation_goals(MISSION_CONFIG)
        patrol_goals = load_primary_patrol_goals(MISSION_CONFIG)
        approach_goals = load_entrance_approach_goals(MISSION_CONFIG)

        self.assertAlmostEqual(start.x, -0.95, places=3)
        self.assertAlmostEqual(start.y, -1.18, places=3)
        self.assertAlmostEqual(start.yaw, 1.5708, places=3)
        self.assertAlmostEqual(goal.x, 0.15, places=3)
        self.assertAlmostEqual(goal.y, 0.95, places=3)
        self.assertEqual(len(patrol_goals), 5)
        self.assertAlmostEqual(patrol_goals[0].x, -0.95, places=3)
        self.assertAlmostEqual(patrol_goals[-1].x, 0.95, places=3)
        self.assertEqual(len(approach_goals), 1)
        self.assertAlmostEqual(approach_goals[0].x, 0.15, places=3)
        self.assertAlmostEqual(approach_goals[0].y, 1.12, places=3)
        self.assertEqual(status_name(4), "SUCCEEDED")
        self.assertAlmostEqual(quaternion_from_yaw(0.0)[3], 1.0, places=3)

    def test_core_scan_loads_four_configured_scan_goals(self):
        from factory_bringup.core_scan_check import build_core_scan_spawn_args, load_core_scan_goals

        goals = load_core_scan_goals(MISSION_CONFIG)
        spawn_args = dict(item.split(":=", 1) for item in build_core_scan_spawn_args(MISSION_CONFIG))

        self.assertEqual(len(goals), 5)
        self.assertAlmostEqual(goals[0].x, 0.15, places=3)
        self.assertAlmostEqual(goals[0].y, -0.95, places=3)
        self.assertAlmostEqual(goals[0].yaw, -1.5708, places=3)
        self.assertAlmostEqual(goals[2].x, 0.45, places=3)
        self.assertAlmostEqual(goals[2].y, -0.35, places=3)
        self.assertAlmostEqual(goals[2].yaw, 3.1416, places=3)
        self.assertAlmostEqual(goals[-1].x, 0.75, places=3)
        self.assertAlmostEqual(goals[-1].y, 0.20, places=3)
        self.assertAlmostEqual(goals[-1].yaw, 0.0, places=3)
        self.assertAlmostEqual(float(spawn_args["spawn_x"]), goals[0].x, places=3)
        self.assertAlmostEqual(float(spawn_args["spawn_y"]), goals[0].y, places=3)
        self.assertAlmostEqual(float(spawn_args["spawn_yaw"]), goals[0].yaw, places=3)

    def test_core_scan_result_requires_route_and_core_status_complete(self):
        from factory_bringup.core_scan_check import CoreScanCheckResult
        from factory_bringup.nav_entry_check import (
            NavPose2D,
            OdomPoint,
            STATUS_ABORTED,
            STATUS_POSITION_REACHED,
            STATUS_TIMEOUT,
        )

        final_goal = NavPose2D(0.75, 0.20, 0.0)
        passing = CoreScanCheckResult(
            route_expected=5,
            route_reached=5,
            final_goal=final_goal,
            end_odom=OdomPoint(0.76, 0.19),
            sample_count=12,
            goal_tolerance=0.24,
            action_status=STATUS_POSITION_REACHED,
            status_line="CORE 4/4",
        )
        missing_tag = CoreScanCheckResult(
            route_expected=5,
            route_reached=5,
            final_goal=final_goal,
            end_odom=OdomPoint(0.76, 0.19),
            sample_count=12,
            goal_tolerance=0.24,
            action_status=STATUS_POSITION_REACHED,
            status_line="CORE 3/4",
        )
        skipped_route = CoreScanCheckResult(
            route_expected=5,
            route_reached=4,
            final_goal=final_goal,
            end_odom=OdomPoint(0.76, 0.19),
            sample_count=12,
            goal_tolerance=0.24,
            action_status=STATUS_POSITION_REACHED,
            status_line="CORE 4/4",
        )
        nav_failed = CoreScanCheckResult(
            route_expected=5,
            route_reached=5,
            final_goal=final_goal,
            end_odom=OdomPoint(0.76, 0.19),
            sample_count=12,
            goal_tolerance=0.24,
            action_status=STATUS_ABORTED,
            status_line="CORE 3/4",
        )
        visual_complete_after_nav_timeout = CoreScanCheckResult(
            route_expected=1,
            route_reached=1,
            final_goal=final_goal,
            end_odom=OdomPoint(-0.10, -0.80),
            sample_count=12,
            goal_tolerance=0.24,
            action_status=STATUS_TIMEOUT,
            status_line="CORE 4/4",
        )

        self.assertTrue(passing.ok)
        self.assertTrue(visual_complete_after_nav_timeout.ok)
        self.assertEqual(
            passing.output_line,
            "CORE SCAN PASS route_reached=5/5 status=CORE 4/4 action=POSITION_REACHED distance_to_goal=0.014m",
        )
        self.assertFalse(missing_tag.ok)
        self.assertFalse(skipped_route.ok)
        self.assertFalse(nav_failed.ok)

    def test_core_scan_visual_reacquire_goals_are_derived_from_missing_tags(self):
        from factory_bringup.core_scan_check import (
            CoreTagView,
            build_visual_reacquire_goals,
            parse_core_detail,
        )
        from factory_bringup.nav_entry_check import OdomPoint

        stable, missing = parse_core_detail('{"stable_tag_ids":[12,13],"missing_tag_ids":[11,14]}')
        tag_views = {
            11: CoreTagView(tag_id=11, x=0.15, y=-1.47, yaw=1.5708),
            14: CoreTagView(tag_id=14, x=1.47, y=0.20, yaw=3.1416),
        }

        goals = build_visual_reacquire_goals(
            tag_views=tag_views,
            missing_tag_ids=missing,
            current=OdomPoint(0.15, -0.05),
            observe_distance=0.52,
            side_offset=0.20,
        )

        self.assertEqual(stable, (12, 13))
        self.assertEqual(missing, (11, 14))
        self.assertGreaterEqual(len(goals), 2)
        tag11_goals = [goal for goal in goals if abs(goal.y - (-0.95)) < 0.03]
        self.assertTrue(tag11_goals)
        self.assertTrue(all(abs(goal.x - 0.15) >= 0.15 for goal in tag11_goals))

    def test_primary_patrol_route_is_generated_from_lanes_and_inspection_targets(self):
        from factory_mission.route_planner import build_primary_patrol_route

        route = build_primary_patrol_route(
            {
                "lanes": {
                    "top_corridor": {
                        "axis": "y",
                        "coordinate": 1.12,
                        "face": [0.0, 1.0],
                        "min_variable": -0.10,
                        "max_variable": 0.95,
                    }
                },
                "inspection_targets": [
                    {"id": "H4", "sign_xy": [-0.10, 1.464], "lane": "top_corridor"},
                    {"id": "H5", "sign_xy": [1.10, 1.464], "lane": "top_corridor"},
                ],
            }
        )

        self.assertEqual(len(route), 2)
        self.assertAlmostEqual(route[0].x, -0.10, places=3)
        self.assertAlmostEqual(route[0].y, 1.12, places=3)
        self.assertAlmostEqual(route[0].yaw, 1.5708, places=3)
        self.assertAlmostEqual(route[1].x, 0.95, places=3)
        self.assertAlmostEqual(route[1].y, 1.12, places=3)

    def test_nav_entry_defaults_to_primary_patrol_route_before_entrance(self):
        check_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "nav_entry_check.py").read_text(
            encoding="utf-8"
        )
        params_text = MISSION_CONFIG.read_text(encoding="utf-8")

        self.assertIn("primary_patrol_route", params_text)
        self.assertNotIn("primary_patrol_goals:", params_text)
        self.assertIn("entrance_approach_goals", params_text)
        self.assertIn("build_primary_patrol_route", check_text)
        self.assertIn("load_primary_patrol_goals", check_text)
        self.assertIn("load_entrance_approach_goals", check_text)
        self.assertIn("[NAV] primary_route=", check_text)
        self.assertIn("[NAV] entrance_approach=", check_text)
        self.assertIn("patrol_goal_tolerance", check_text)
        self.assertIn("start_tolerance", check_text)
        self.assertIn("[NAV] start_error=", check_text)
        self.assertIn("goal_retry_count", check_text)
        self.assertIn("RETRYABLE_NAV_STATUSES", check_text)
        self.assertIn("waypoint_settle", check_text)
        self.assertIn("wait_for_initial_pose_subscriber", check_text)
        self.assertIn("wait_for_map_to_odom", check_text)
        self.assertIn("--localization-timeout", check_text)
        self.assertIn("default=0.22", check_text)
        self.assertIn("--direct", check_text)

    def test_factory_bringup_installs_nav_entry_check(self):
        setup_text = (ROOT / "src" / "factory_bringup" / "setup.py").read_text(encoding="utf-8")
        package_text = (ROOT / "src" / "factory_bringup" / "package.xml").read_text(encoding="utf-8")
        script_text = START_SCRIPT.read_text(encoding="utf-8")

        self.assertIn("check_nav_entry = factory_bringup.nav_entry_check:main", setup_text)
        self.assertIn("check_core_scan = factory_bringup.core_scan_check:main", setup_text)
        self.assertIn("run_task_chain = factory_bringup.task_chain:main", setup_text)
        self.assertIn("<exec_depend>nav2_msgs</exec_depend>", package_text)
        self.assertIn("<exec_depend>tf2_ros</exec_depend>", package_text)
        self.assertIn("<exec_depend>ament_index_python</exec_depend>", package_text)
        self.assertIn("--nav-entry-local", script_text)
        self.assertIn("--core-scan-local", script_text)
        self.assertIn("factory_bringup.core_scan_check --print-spawn-args", script_text)

    def test_start_script_resets_stale_simulation_before_formal_demo(self):
        script_text = START_SCRIPT.read_text(encoding="utf-8")

        self.assertIn("clean_previous_simulation", script_text)
        self.assertIn("C15_SKIP_CLEAN_START", script_text)
        self.assertIn("pkill -f", script_text)
        self.assertIn("gzserver", script_text)
        self.assertIn("gzclient", script_text)
        self.assertIn("rviz2", script_text)
        self.assertIn("ros2 daemon stop", script_text)

    def test_core_scan_check_reuses_nav2_route_and_waits_for_core_status(self):
        check_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "core_scan_check.py").read_text(
            encoding="utf-8"
        )

        self.assertIn("load_core_scan_goals", check_text)
        self.assertIn("navigation_goals", check_text)
        self.assertIn("core_scan_points", check_text)
        self.assertIn("NavEntryCheckNode", check_text)
        self.assertIn("wait_for_core_status", check_text)
        self.assertIn("rotate_for_core_status", check_text)
        self.assertIn("[CORE_SCAN][SWEEP]", check_text)
        self.assertIn("skip_to_next=true", check_text)
        self.assertIn("/factory_vision/core_targets", check_text)
        self.assertIn("CORE SCAN", check_text)

    def test_nav_entry_skips_initial_pose_when_map_to_odom_is_already_ready(self):
        check_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "nav_entry_check.py").read_text(
            encoding="utf-8"
        )

        self.assertIn("localization_precheck_timeout", check_text)
        self.assertIn("localization_ready = node.wait_for_map_to_odom", check_text)
        self.assertIn("if not localization_ready:", check_text)

    def test_task_chain_builds_full_order_with_stage_defaults(self):
        from factory_bringup.task_chain import build_task_chain, format_command, make_parser

        stages = build_task_chain(make_parser().parse_args([]))

        self.assertEqual(
            [stage.key for stage in stages],
            ["nav_entry", "entry_alignment", "entry_clearing", "core_entry", "core_scan"],
        )
        self.assertEqual(
            stages[0].command,
            (
                "ros2",
                "run",
                "factory_bringup",
                "check_nav_entry",
                "--segment-timeout",
                "35",
                "--initial-pose-subscriber-timeout",
                "30",
                "--initial-pose-repeat",
                "60",
                "--initial-pose-settle",
                "2",
                "--localization-timeout",
                "60",
            ),
        )
        self.assertEqual(
            stages[-1].command,
            (
                "ros2",
                "run",
                "factory_bringup",
                "check_core_scan",
                "--goal-tolerance",
                "0.35",
                "--segment-timeout",
                "30",
                "--goal-retry-count",
                "0",
                "--waypoint-settle",
                "1.2",
                "--skip-initial-pose",
            ),
        )
        self.assertEqual(
            format_command(stages[0].command),
            "ros2 run factory_bringup check_nav_entry --segment-timeout 35 "
            "--initial-pose-subscriber-timeout 30 --initial-pose-repeat 60 "
            "--initial-pose-settle 2 --localization-timeout 60",
        )

    def test_task_chain_supports_skip_and_extra_stage_args(self):
        from factory_bringup.task_chain import build_task_chain, make_parser

        args = make_parser().parse_args(
            [
                "--skip-entry-alignment",
                "--nav-entry-args",
                "--goal-tolerance 0.28",
                "--core-scan-args",
                "--goal-tolerance 0.25",
            ]
        )
        stages = build_task_chain(args)

        self.assertEqual([stage.key for stage in stages], ["nav_entry", "entry_clearing", "core_entry", "core_scan"])
        self.assertEqual(stages[0].command[-2:], ("--goal-tolerance", "0.28"))
        self.assertEqual(stages[-1].command[-2:], ("--goal-tolerance", "0.25"))

    def test_task_chain_stops_at_first_failed_stage(self):
        from factory_bringup.task_chain import TaskStage, run_task_chain

        calls = []

        def fake_runner(command):
            calls.append(tuple(command))
            return subprocess.CompletedProcess(command, 7 if len(calls) == 2 else 0)

        stages = (
            TaskStage("nav_entry", "nav", ("stage-one",)),
            TaskStage("entry_clearing", "clearing", ("stage-two",)),
            TaskStage("core_scan", "scan", ("stage-three",)),
        )
        result = run_task_chain(stages, stage_settle=0.0, runner=fake_runner)

        self.assertEqual(calls, [("stage-one",), ("stage-two",)])
        self.assertFalse(result.ok)
        self.assertEqual(result.output_line, "FULL TASK CHAIN FAIL stages=1/3 failed=entry_clearing code=7")

    def test_nav_entry_uses_zero_header_stamp_for_sim_time_compatibility(self):
        check_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "nav_entry_check.py").read_text(
            encoding="utf-8"
        )

        self.assertNotIn("header.stamp = self.get_clock().now().to_msg()", check_text)


if __name__ == "__main__":
    unittest.main()
