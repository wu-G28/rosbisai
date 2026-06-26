import math
import re
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
START_SCRIPT = ROOT / "start.sh"
sys.path.insert(0, str(ROOT / "src" / "factory_mission"))
sys.path.insert(0, str(ROOT / "src" / "factory_vision"))
sys.path.insert(0, str(ROOT / "src" / "factory_bringup"))


class GeometryAndClearingTests(unittest.TestCase):
    def test_competition_geometry_blocks_door_and_allows_robot_after_clearing(self):
        from factory_mission.geometry import DoorGeometry, Pose2D

        geometry = DoorGeometry(
            center=Pose2D(0.15, 0.40, -1.5708),
            normal=(0.0, -1.0),
            door_width=0.50,
            obstacle_size=0.30,
            robot_width=0.38,
            required_clear_width=0.42,
        )

        self.assertAlmostEqual(geometry.side_gap_when_blocked(), 0.10, places=3)
        self.assertTrue(geometry.obstacle_blocks_door(Pose2D(0.15, 0.40, 0.0)))
        self.assertFalse(geometry.is_robot_width_safe_when_blocked())
        self.assertTrue(geometry.is_robot_width_safe_after_clearing())
        self.assertTrue(geometry.obstacle_has_left_door_projection(Pose2D(0.15, 0.00, 0.0)))

    def test_push_plan_is_derived_from_entrance_geometry_not_hardcoded_waypoints(self):
        from factory_mission.geometry import DoorGeometry, Pose2D
        from factory_mission.push_planner import PushPlanner

        geometry = DoorGeometry(
            center=Pose2D(0.15, 0.40, -1.5708),
            normal=(0.0, -1.0),
            door_width=0.50,
            obstacle_size=0.30,
            robot_width=0.38,
            required_clear_width=0.42,
        )
        plan = PushPlanner(push_prepare_distance=0.55, core_observe_distance=0.45).build_plan(geometry)

        self.assertAlmostEqual(plan.prepare_pose.x, 0.15, places=3)
        self.assertAlmostEqual(plan.prepare_pose.y, 0.95, places=3)
        self.assertAlmostEqual(plan.prepare_pose.yaw, -1.5708, places=3)
        self.assertAlmostEqual(plan.core_observe_pose.x, 0.15, places=3)
        self.assertAlmostEqual(plan.core_observe_pose.y, -0.05, places=3)
        self.assertEqual(plan.control_mode, "physics_contact_only")
        self.assertFalse(plan.uses_gazebo_state_teleport)

    def test_terminal_alignment_controller_closes_last_approach_error(self):
        from factory_mission.geometry import DoorGeometry, Pose2D
        from factory_mission.terminal_alignment import (
            AlignmentTolerances,
            TerminalAlignmentController,
            TerminalAlignmentResult,
        )

        geometry = DoorGeometry(
            center=Pose2D(0.15, 0.40, -1.5708),
            normal=(0.0, -1.0),
            door_width=0.50,
            obstacle_size=0.30,
            robot_width=0.38,
            required_clear_width=0.42,
        )
        target = geometry.offset_pose(-0.55)
        controller = TerminalAlignmentController(target=target, geometry=geometry)
        command = controller.command_for(Pose2D(0.33, 1.15, -1.5708))
        user_observed_offset = controller.command_for(Pose2D(0.271, 0.986, -1.674))
        full_chain_failed_offset = controller.command_for(Pose2D(0.255, 1.070, -2.130))
        final_heading_command = controller.command_for(Pose2D(0.150, 0.950, -2.130))
        aligned = TerminalAlignmentResult(
            target=target,
            end=Pose2D(0.152, 0.948, -1.56),
            geometry=geometry,
            tolerances=AlignmentTolerances(lateral=0.04, forward=0.04, heading=0.12),
            sample_count=8,
        )

        self.assertGreater(command.linear_x, 0.0)
        self.assertLess(command.angular_z, 0.0)
        self.assertFalse(command.done)
        self.assertGreater(user_observed_offset.linear_x, 0.0)
        self.assertLess(user_observed_offset.angular_z, 0.0)
        self.assertFalse(user_observed_offset.done)
        self.assertGreater(full_chain_failed_offset.linear_x, 0.0)
        self.assertLess(full_chain_failed_offset.angular_z, 0.0)
        self.assertEqual(final_heading_command.linear_x, 0.0)
        self.assertGreater(final_heading_command.angular_z, 0.0)
        self.assertTrue(controller.command_for(Pose2D(0.15, 0.95, -1.5708)).done)
        self.assertTrue(aligned.ok)
        self.assertEqual(
            aligned.output_line,
            "ALIGN PASS lateral_error=0.002m forward_error=0.002m heading_error=0.011rad samples=8",
        )


class VisionTrackingTests(unittest.TestCase):
    def test_tracker_confirms_after_three_stable_observations_and_merges_positions(self):
        from factory_vision.tracking import TargetObservation, TargetTracker

        tracker = TargetTracker(min_confirm_count=3, merge_distance=0.25)
        observations = [
            TargetObservation("primary_fire", 0.70, 1.00, 0.91),
            TargetObservation("primary_fire", 0.76, 1.04, 0.88),
            TargetObservation("primary_fire", 0.73, 1.02, 0.94),
        ]

        confirmed = []
        for obs in observations:
            confirmed.extend(tracker.add_observation(obs))

        self.assertEqual(len(confirmed), 1)
        self.assertEqual(confirmed[0].class_name, "primary_fire")
        self.assertGreaterEqual(confirmed[0].confirm_count, 3)
        self.assertAlmostEqual(confirmed[0].x, 0.727, places=2)
        self.assertAlmostEqual(confirmed[0].y, 1.020, places=2)

    def test_marker_label_contains_class_tag_and_map_coordinates(self):
        from factory_vision.marker_math import CoreTargetMarker

        marker = CoreTargetMarker(class_name="core_fire", tag_id=11, x=2.56, y=1.30)

        self.assertEqual(marker.marker_id, 11)
        self.assertEqual(marker.text_label(), "core_fire | tag_11 | x=2.56 y=1.30")

    def test_core_target_config_loads_four_current_map_targets(self):
        from factory_vision.core_targets import load_core_targets, summarize_core_targets

        targets = load_core_targets(ROOT / "src" / "factory_vision" / "config" / "tag_map.yaml")

        self.assertEqual([target.tag_id for target in targets], [11, 12, 13, 14])
        self.assertEqual([target.class_name for target in targets], ["core_fire", "core_victim", "core_leak", "core_danger"])
        self.assertAlmostEqual(targets[0].x, 0.15, places=3)
        self.assertAlmostEqual(targets[0].y, -1.47, places=3)
        self.assertAlmostEqual(targets[3].x, 1.47, places=3)
        self.assertAlmostEqual(targets[3].y, 0.20, places=3)

        summary = summarize_core_targets(targets)
        self.assertEqual(summary.count, 4)
        self.assertEqual(summary.expected_count, 4)
        self.assertEqual(summary.status_line, "CORE 4/4")

    def test_core_v1_marker_records_include_position_and_text_for_each_target(self):
        from factory_vision.core_targets import CoreTargetSpec, build_core_marker_records

        targets = [
            CoreTargetSpec(tag_id=11, class_name="core_fire", display_name="Core fire", x=0.15, y=-1.47, yaw=1.5708),
            CoreTargetSpec(tag_id=12, class_name="core_victim", display_name="Core victim", x=1.00, y=-1.47, yaw=1.5708),
        ]

        records = build_core_marker_records(targets)

        self.assertEqual(len(records), 4)
        self.assertEqual([record.kind for record in records], ["position", "label", "position", "label"])
        self.assertEqual(records[1].marker_id, 1011)
        self.assertEqual(records[1].text, "core_fire | tag_11 | x=0.15 y=-1.47")

    def test_core_marker_check_requires_status_and_position_label_markers(self):
        from factory_vision.core_targets import CoreMarkerCheckResult

        passing = CoreMarkerCheckResult(status_line="CORE 4/4", marker_count=8, expected_targets=4)
        missing_markers = CoreMarkerCheckResult(status_line="CORE 4/4", marker_count=4, expected_targets=4)
        missing_status = CoreMarkerCheckResult(status_line="", marker_count=8, expected_targets=4)

        self.assertTrue(passing.ok)
        self.assertEqual(passing.expected_marker_count, 8)
        self.assertEqual(passing.output_line, "CORE MARKERS 8/8")
        self.assertFalse(missing_markers.ok)
        self.assertFalse(missing_status.ok)

    def test_apriltag_bridge_uses_tag_map_ids_without_hardcoded_classes(self):
        from factory_vision.core_targets import class_by_tag_id, coerce_apriltag_id, load_core_targets

        targets = load_core_targets(ROOT / "src" / "factory_vision" / "config" / "tag_map.yaml")

        self.assertEqual(
            class_by_tag_id(targets),
            {
                11: "core_fire",
                12: "core_victim",
                13: "core_leak",
                14: "core_danger",
            },
        )
        self.assertEqual(coerce_apriltag_id(11), 11)
        self.assertEqual(coerce_apriltag_id([12]), 12)
        self.assertEqual(coerce_apriltag_id((13,)), 13)
        self.assertIsNone(coerce_apriltag_id([]))
        self.assertIsNone(coerce_apriltag_id("tag14"))

    def test_apriltag_status_requires_stable_real_detections(self):
        from factory_vision.core_targets import CoreTagDetectionTracker

        tracker = CoreTagDetectionTracker([11, 12, 13, 14], min_stable_count=2)

        self.assertEqual(tracker.update([11, 12, 13, 14]).status_line, "CORE 0/4")
        summary = tracker.update([11, 12, 13, 14])

        self.assertEqual(summary.status_line, "CORE 4/4")
        self.assertTrue(summary.complete)
        self.assertEqual(tracker.stable_tag_ids, (11, 12, 13, 14))

    def test_apriltag_status_can_reset_missing_targets_when_configured(self):
        from factory_vision.core_targets import CoreTagDetectionTracker

        tracker = CoreTagDetectionTracker([11, 12], min_stable_count=1, keep_last_pose_on_loss=False)

        self.assertEqual(tracker.update([11, 12]).status_line, "CORE 2/2")
        self.assertEqual(tracker.update([11]).status_line, "CORE 1/2")

    def test_apriltag_core_detections_are_gated_until_core_entry(self):
        from factory_vision.apriltag_marker_node import core_entry_status_allows_detection

        self.assertFalse(core_entry_status_allows_detection(""))
        self.assertFalse(core_entry_status_allows_detection("CORE ENTRY FAIL forward_offset=0.100m"))
        self.assertTrue(core_entry_status_allows_detection("CORE ENTRY PASS forward_offset=0.456m"))


class MissionStateMachineTests(unittest.TestCase):
    def test_state_machine_uses_required_competition_sequence(self):
        from factory_mission.state_machine import MissionStateMachine

        machine = MissionStateMachine()
        visited = [machine.current_state]
        while not machine.is_finished:
            visited.append(machine.advance())

        self.assertEqual(
            visited,
            [
                "INIT",
                "CHECK_SYSTEM",
                "PRIMARY_SCAN",
                "VERIFY_PRIMARY_COMPLETE",
                "SEARCH_ENTRANCE",
                "PLAN_PUSH",
                "PUSH_OBSTACLE",
                "VERIFY_CLEARANCE",
                "ENTER_CORE",
                "CORE_SCAN_INIT",
                "CORE_360_SCAN",
                "CORE_TARGET_FUSION",
                "PUBLISH_CORE_MARKERS",
                "FINISH",
            ],
        )

    def test_mission_gate_status_requires_real_stage_passes(self):
        from factory_mission.state_machine import (
            CLEARING_STATUS_TOPIC,
            CORE_ENTRY_STATUS_TOPIC,
            CORE_TARGETS_STATUS_TOPIC,
            PRIMARY_STATUS_TOPIC,
            MissionGateStatus,
        )

        gates = MissionGateStatus()

        self.assertFalse(gates.gate_satisfied("VERIFY_PRIMARY_COMPLETE"))
        gates.update_from_status(PRIMARY_STATUS_TOPIC, "PRIMARY 4/5")
        self.assertFalse(gates.gate_satisfied("VERIFY_PRIMARY_COMPLETE"))
        gates.update_from_status(PRIMARY_STATUS_TOPIC, "PRIMARY 5/5")
        self.assertTrue(gates.gate_satisfied("VERIFY_PRIMARY_COMPLETE"))

        self.assertFalse(gates.gate_satisfied("VERIFY_CLEARANCE"))
        gates.update_from_status(CLEARING_STATUS_TOPIC, "CLEARING PASS displacement=0.369m")
        self.assertTrue(gates.gate_satisfied("VERIFY_CLEARANCE"))

        self.assertFalse(gates.gate_satisfied("ENTER_CORE"))
        gates.update_from_status(CORE_ENTRY_STATUS_TOPIC, "CORE ENTRY PASS forward_offset=0.456m")
        self.assertTrue(gates.gate_satisfied("ENTER_CORE"))

        self.assertFalse(gates.gate_satisfied("CORE_TARGET_FUSION"))
        gates.update_from_status(CORE_TARGETS_STATUS_TOPIC, "CORE 4/4")
        self.assertTrue(gates.gate_satisfied("CORE_TARGET_FUSION"))
        self.assertTrue(gates.gate_satisfied("CHECK_SYSTEM"))

    def test_mission_gate_check_publishes_demo_passes_for_full_mission(self):
        from factory_bringup.mission_gate_check import MISSION_GATE_MESSAGES, MissionGateCheckResult
        from factory_mission.state_machine import (
            CLEARING_STATUS_TOPIC,
            CORE_ENTRY_STATUS_TOPIC,
            CORE_TARGETS_STATUS_TOPIC,
            PRIMARY_STATUS_TOPIC,
            MissionStateMachine,
        )

        self.assertEqual(MISSION_GATE_MESSAGES["VERIFY_PRIMARY_COMPLETE"], (PRIMARY_STATUS_TOPIC, "PRIMARY 5/5"))
        self.assertEqual(
            MISSION_GATE_MESSAGES["VERIFY_CLEARANCE"],
            (CLEARING_STATUS_TOPIC, "CLEARING PASS displacement=0.369m"),
        )
        self.assertEqual(
            MISSION_GATE_MESSAGES["ENTER_CORE"],
            (CORE_ENTRY_STATUS_TOPIC, "CORE ENTRY PASS forward_offset=0.456m"),
        )
        self.assertEqual(MISSION_GATE_MESSAGES["CORE_TARGET_FUSION"], (CORE_TARGETS_STATUS_TOPIC, "CORE 4/4"))

        passing = MissionGateCheckResult(
            visited_states=tuple(MissionStateMachine.STATES),
            sent_gate_topics=tuple(topic for topic, _data in MISSION_GATE_MESSAGES.values()),
        )
        started_after_launch = MissionGateCheckResult(
            visited_states=("VERIFY_PRIMARY_COMPLETE", "VERIFY_CLEARANCE", "ENTER_CORE", "CORE_TARGET_FUSION", "FINISH"),
            sent_gate_topics=tuple(topic for topic, _data in MISSION_GATE_MESSAGES.values()),
        )
        missing_gate = MissionGateCheckResult(
            visited_states=tuple(MissionStateMachine.STATES),
            sent_gate_topics=(PRIMARY_STATUS_TOPIC,),
        )

        self.assertTrue(passing.visited_in_order)
        self.assertTrue(passing.ok)
        self.assertEqual(passing.output_line, "MISSION GATES PASS visited=14/14 gates=4/4 final_state=FINISH")
        self.assertTrue(started_after_launch.ok)
        self.assertEqual(started_after_launch.covered_state_count, 14)
        self.assertFalse(missing_gate.ok)


class ProjectStructureTests(unittest.TestCase):
    def test_camera_mount_is_lower_than_entry_obstacle_top(self):
        robot_text = (ROOT / "src" / "factory_description" / "urdf" / "rescue_robot.urdf.xacro").read_text(
            encoding="utf-8"
        )
        world_text = (ROOT / "src" / "factory_gazebo" / "worlds" / "factory_rescue.world").read_text(
            encoding="utf-8"
        )

        camera_match = re.search(
            r'<joint name="camera_joint".*?<origin xyz="([0-9.]+) [^ ]+ ([0-9.]+)" rpy="0 ([0-9.]+) 0"',
            robot_text,
            re.S,
        )
        sensor_joint_match = re.search(r'<joint name="camera_sensor_joint".*?<origin xyz="([0-9.]+) ', robot_text, re.S)
        obstacle_match = re.search(
            r'<model name="entry_obstacle_red_30cm".*?<pose>[^ ]+ [^ ]+ ([0-9.]+).*?'
            r'<box><size>0\.30 0\.30 ([0-9.]+)</size></box>',
            world_text,
            re.S,
        )
        self.assertIsNotNone(camera_match)
        self.assertIsNotNone(sensor_joint_match)
        self.assertIsNotNone(obstacle_match)

        camera_mount_z = float(camera_match.group(2))
        camera_pitch = float(camera_match.group(3))
        sensor_forward_offset = float(sensor_joint_match.group(1))
        camera_sensor_z = camera_mount_z - sensor_forward_offset * math.sin(camera_pitch)
        obstacle_center_z = float(obstacle_match.group(1))
        obstacle_height = float(obstacle_match.group(2))

        self.assertAlmostEqual(camera_mount_z, 0.205, places=3)
        self.assertAlmostEqual(camera_sensor_z, 0.203, places=3)
        self.assertAlmostEqual(obstacle_center_z + obstacle_height / 2.0, 0.30, places=3)
        self.assertLess(camera_sensor_z, obstacle_center_z + obstacle_height / 2.0)

    def test_camera_near_clip_does_not_hide_close_entry_obstacle(self):
        robot_text = (ROOT / "src" / "factory_description" / "urdf" / "rescue_robot.urdf.xacro").read_text(
            encoding="utf-8"
        )
        near_match = re.search(r"<clip><near>([0-9.]+)</near><far>", robot_text)
        sensor_joint_match = re.search(r'<joint name="camera_sensor_joint".*?<origin xyz="([0-9.]+) ', robot_text, re.S)
        camera_match = re.search(
            r'<joint name="camera_joint".*?<origin xyz="([0-9.]+) [^"]+" rpy="0 ([0-9.]+) 0"',
            robot_text,
            re.S,
        )
        self.assertIsNotNone(near_match)
        self.assertIsNotNone(sensor_joint_match)
        self.assertIsNotNone(camera_match)

        near_clip = float(near_match.group(1))
        sensor_forward_offset = float(sensor_joint_match.group(1))
        camera_forward_offset = float(camera_match.group(1))
        camera_pitch = float(camera_match.group(2))
        obstacle_visible_face_distance = 0.25 - camera_forward_offset - sensor_forward_offset * math.cos(camera_pitch)

        self.assertAlmostEqual(obstacle_visible_face_distance, 0.065, places=3)
        self.assertGreater(obstacle_visible_face_distance, 0.05)
        self.assertLess(near_clip, obstacle_visible_face_distance)
        self.assertLessEqual(near_clip, 0.01)

    def test_camera_sensor_origin_is_in_front_of_its_visual_shell(self):
        robot_text = (ROOT / "src" / "factory_description" / "urdf" / "rescue_robot.urdf.xacro").read_text(
            encoding="utf-8"
        )
        sensor_joint_match = re.search(r'<joint name="camera_sensor_joint".*?<origin xyz="([0-9.]+) ', robot_text, re.S)
        self.assertIsNotNone(sensor_joint_match)

        sensor_forward_offset = float(sensor_joint_match.group(1))
        camera_case_front = 0.055 / 2.0
        lens_outer_front = 0.034 + 0.006 / 2.0

        self.assertGreater(sensor_forward_offset, camera_case_front)
        self.assertGreater(sensor_forward_offset, lens_outer_front)
        self.assertIn('<gazebo reference="camera_sensor_link">', robot_text)
        self.assertIn("<frame_name>camera_sensor_link</frame_name>", robot_text)

    def test_camera_stays_behind_push_plate_and_obstacle_occludes_contact_view(self):
        robot_text = (ROOT / "src" / "factory_description" / "urdf" / "rescue_robot.urdf.xacro").read_text(
            encoding="utf-8"
        )
        world_text = (ROOT / "src" / "factory_gazebo" / "worlds" / "factory_rescue.world").read_text(
            encoding="utf-8"
        )

        camera_match = re.search(
            r'<joint name="camera_joint".*?<origin xyz="([0-9.]+) [^ ]+ ([0-9.]+)" rpy="0 ([0-9.]+) 0"',
            robot_text,
            re.S,
        )
        sensor_joint_match = re.search(r'<joint name="camera_sensor_joint".*?<origin xyz="([0-9.]+) ', robot_text, re.S)
        push_joint_match = re.search(
            r'<joint name="push_plate_joint".*?<origin xyz="([0-9.]+) [^ ]+ ([0-9.]+)"',
            robot_text,
            re.S,
        )
        bumper_origin_match = re.search(
            r'<collision name="bumper_center_collision".*?<origin xyz="([0-9.]+) [^"]+"',
            robot_text,
            re.S,
        )
        bumper_height_match = re.search(r'<xacro:property name="bumper_height" value="([0-9.]+)"', robot_text)
        bumper_thickness_match = re.search(r'<xacro:property name="bumper_thickness" value="([0-9.]+)"', robot_text)
        fov_match = re.search(r"<horizontal_fov>([0-9.]+)</horizontal_fov>", robot_text)
        obstacle_match = re.search(
            r'<model name="entry_obstacle_red_30cm".*?<pose>[^ ]+ [^ ]+ ([0-9.]+).*?'
            r'<box><size>0\.30 0\.30 ([0-9.]+)</size></box>',
            world_text,
            re.S,
        )
        for match in (
            camera_match,
            sensor_joint_match,
            push_joint_match,
            bumper_origin_match,
            bumper_height_match,
            bumper_thickness_match,
            fov_match,
            obstacle_match,
        ):
            self.assertIsNotNone(match)

        camera_x = float(camera_match.group(1))
        camera_z = float(camera_match.group(2))
        camera_pitch = float(camera_match.group(3))
        sensor_x = float(sensor_joint_match.group(1))
        sensor_forward = camera_x + sensor_x * math.cos(camera_pitch)
        sensor_z = camera_z - sensor_x * math.sin(camera_pitch)
        push_plate_front = (
            float(push_joint_match.group(1))
            + float(bumper_origin_match.group(1))
            + float(bumper_thickness_match.group(1)) / 2.0
        )
        push_plate_top = float(push_joint_match.group(2)) + float(bumper_height_match.group(1)) / 2.0
        obstacle_center_z = float(obstacle_match.group(1))
        obstacle_height = float(obstacle_match.group(2))
        obstacle_bottom = obstacle_center_z - obstacle_height / 2.0
        obstacle_top = obstacle_center_z + obstacle_height / 2.0
        contact_face_distance = push_plate_front - sensor_forward
        vertical_half_fov = math.atan(math.tan(float(fov_match.group(1)) / 2.0) * (480.0 / 640.0))
        obstacle_top_angle = math.atan2(obstacle_top - sensor_z, contact_face_distance)
        obstacle_bottom_angle = math.atan2(obstacle_bottom - sensor_z, contact_face_distance)

        self.assertGreater(contact_face_distance, 0.02)
        self.assertLess(sensor_forward, push_plate_front)
        self.assertGreater(sensor_z, push_plate_top)
        self.assertGreater(obstacle_top_angle, vertical_half_fov)
        self.assertLess(obstacle_bottom_angle, -vertical_half_fov)

    def test_workspace_has_expected_ros2_packages_and_entrypoint(self):
        expected_paths = [
            ROOT / "start.sh",
            ROOT / "src" / "factory_description" / "package.xml",
            ROOT / "src" / "factory_gazebo" / "package.xml",
            ROOT / "src" / "factory_navigation" / "package.xml",
            ROOT / "src" / "factory_vision" / "package.xml",
            ROOT / "src" / "factory_mission" / "package.xml",
            ROOT / "src" / "factory_bringup" / "package.xml",
            ROOT / "config" / "mission_params.yaml",
            ROOT / "submission" / "README.md",
        ]

        missing = [str(path.relative_to(ROOT)) for path in expected_paths if not path.exists()]
        self.assertEqual(missing, [])

    def test_start_script_prefers_hardware_rendering_when_wslg_gpu_is_available(self):
        script = START_SCRIPT.read_text(encoding="utf-8")

        self.assertIn("/dev/dxg", script)
        self.assertIn("LIBGL_ALWAYS_SOFTWARE", script)
        self.assertNotIn('export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"', script)

    def test_gazebo_launch_uses_direct_processes_for_wsl_paths(self):
        launch_text = (ROOT / "src" / "factory_gazebo" / "launch" / "gazebo_world.launch.py").read_text(
            encoding="utf-8"
        )

        self.assertIn("ExecuteProcess", launch_text)
        self.assertIn("gzserver", launch_text)
        self.assertIn("libgazebo_ros_factory.so", launch_text)
        self.assertIn("SetEnvironmentVariable", launch_text)
        self.assertIn("GAZEBO_MODEL_PATH", launch_text)
        self.assertIn('"models"', launch_text)
        self.assertIn('DeclareLaunchArgument("gui"', launch_text)
        self.assertIn("IfCondition(gui)", launch_text)
        self.assertIn("ParameterValue", launch_text)
        self.assertIn("value_type=str", launch_text)
        self.assertNotIn("IncludeLaunchDescription", launch_text)

    def test_sim_topic_health_check_covers_only_local_simulation_topics(self):
        from factory_bringup.sim_topic_check import REQUIRED_SIM_TOPICS, status_line

        topics = [spec.topic for spec in REQUIRED_SIM_TOPICS]
        self.assertEqual(
            topics,
            ["/scan", "/odom", "/tf", "/camera/color/image_raw", "/camera/depth/image_raw"],
        )
        self.assertTrue(all(spec.message_type for spec in REQUIRED_SIM_TOPICS))
        self.assertEqual(status_line(5, 5), "SIM TOPICS 5/5")

        setup_text = (ROOT / "src" / "factory_bringup" / "setup.py").read_text(encoding="utf-8")
        self.assertIn("check_sim_topics = factory_bringup.sim_topic_check:main", setup_text)

        check_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "sim_topic_check.py").read_text(encoding="utf-8")
        self.assertNotIn("self._subscriptions = []", check_text)
        self.assertIn("self._topic_subscriptions = []", check_text)

    def test_sensor_topic_relay_keeps_ros_handles_alive(self):
        relay_text = (
            ROOT / "src" / "factory_vision" / "factory_vision" / "sensor_topic_relay_node.py"
        ).read_text(encoding="utf-8")

        self.assertIn("self._relay_publishers = []", relay_text)
        self.assertIn("self._relay_subscriptions = []", relay_text)
        self.assertIn("self._relay_publishers.append(pub)", relay_text)
        self.assertIn("self._relay_subscriptions.append(self.create_subscription", relay_text)
        self.assertNotIn("self._publishers = []", relay_text)
        self.assertIn('"/rgbd_camera/image_raw"', relay_text)
        self.assertIn('"/camera/color/image_raw"', relay_text)
        self.assertIn('"/camera/color/camera_info"', relay_text)

    def test_motion_odom_check_result_requires_odom_displacement(self):
        from factory_bringup.motion_odom_check import MotionCheckResult, OdomPoint, planar_distance

        start = OdomPoint(-0.95, -1.18)
        end = OdomPoint(-0.95, -0.98)
        passing = MotionCheckResult(start=start, end=end, sample_count=5, min_distance=0.05)
        too_short = MotionCheckResult(start=start, end=OdomPoint(-0.95, -1.17), sample_count=5, min_distance=0.05)
        missing_samples = MotionCheckResult(start=start, end=end, sample_count=1, min_distance=0.05)

        self.assertAlmostEqual(planar_distance(start, end), 0.20, places=3)
        self.assertTrue(passing.ok)
        self.assertEqual(passing.output_line, "MOTION ODOM PASS distance=0.200m samples=5")
        self.assertFalse(too_short.ok)
        self.assertFalse(missing_samples.ok)

    def test_entry_clearing_check_requires_physical_obstacle_displacement(self):
        from factory_bringup.entry_clearing_check import (
            ClearingCheckResult,
            clearing_stop_condition,
            make_door_geometry,
        )
        from factory_mission.geometry import Pose2D

        geometry = make_door_geometry(
            entrance_center=(0.15, 0.40),
            entrance_normal=(0.0, -1.0),
            door_width=0.50,
            obstacle_size=0.30,
            robot_width=0.38,
            required_clear_width=0.42,
        )
        passing = ClearingCheckResult(
            start=Pose2D(0.15, 0.40, 0.0),
            end=Pose2D(0.15, 0.00, 0.0),
            geometry=geometry,
            min_displacement=0.35,
            robot_start=Pose2D(0.15, 0.95, -1.5708),
        )
        too_short = ClearingCheckResult(
            start=Pose2D(0.15, 0.40, 0.0),
            end=Pose2D(0.15, 0.25, 0.0),
            geometry=geometry,
            min_displacement=0.35,
            robot_start=Pose2D(0.15, 0.95, -1.5708),
        )
        misaligned_robot = ClearingCheckResult(
            start=Pose2D(0.15, 0.40, 0.0),
            end=Pose2D(0.15, 0.00, 0.0),
            geometry=geometry,
            min_displacement=0.35,
            robot_start=Pose2D(0.28, 0.95, -1.5708),
        )

        self.assertTrue(passing.started_blocking)
        self.assertTrue(passing.cleared_door_projection)
        self.assertAlmostEqual(passing.displacement_along_normal, 0.40, places=3)
        self.assertTrue(clearing_stop_condition(passing.start, passing.end, geometry, 0.35))
        self.assertFalse(clearing_stop_condition(too_short.start, too_short.end, geometry, 0.35))
        self.assertTrue(passing.ok)
        self.assertEqual(
            passing.output_line,
            "CLEARING PASS displacement=0.400m start=(0.150,0.400) end=(0.150,0.000)",
        )
        self.assertFalse(too_short.ok)
        self.assertFalse(misaligned_robot.robot_alignment_ok)
        self.assertFalse(misaligned_robot.ok)

    def test_core_entry_check_requires_robot_to_cross_cleared_entrance(self):
        from factory_bringup.core_entry_check import CoreEntryCheckResult
        from factory_bringup.entry_clearing_check import make_door_geometry
        from factory_mission.geometry import Pose2D

        geometry = make_door_geometry(
            entrance_center=(0.15, 0.40),
            entrance_normal=(0.0, -1.0),
            door_width=0.50,
            obstacle_size=0.30,
            robot_width=0.38,
            required_clear_width=0.42,
        )
        passing = CoreEntryCheckResult(
            start=Pose2D(0.15, 0.25, -1.5708),
            end=Pose2D(0.15, -0.06, -1.5708),
            obstacle_end=Pose2D(0.15, -0.12, 0.0),
            geometry=geometry,
            target_forward_offset=0.45,
            min_travel_distance=0.20,
            max_lateral_error=0.05,
            max_heading_error=0.20,
        )
        not_far_enough = CoreEntryCheckResult(
            start=Pose2D(0.15, 0.25, -1.5708),
            end=Pose2D(0.15, 0.10, -1.5708),
            obstacle_end=Pose2D(0.15, -0.12, 0.0),
            geometry=geometry,
            target_forward_offset=0.45,
            min_travel_distance=0.20,
            max_lateral_error=0.05,
            max_heading_error=0.20,
        )
        obstacle_still_blocking = CoreEntryCheckResult(
            start=Pose2D(0.15, 0.25, -1.5708),
            end=Pose2D(0.15, -0.06, -1.5708),
            obstacle_end=Pose2D(0.15, 0.40, 0.0),
            geometry=geometry,
            target_forward_offset=0.45,
            min_travel_distance=0.20,
            max_lateral_error=0.05,
            max_heading_error=0.20,
        )
        near_wall_offset = CoreEntryCheckResult(
            start=Pose2D(0.15, 0.25, -1.5708),
            end=Pose2D(0.216, -0.06, -1.5708),
            obstacle_end=Pose2D(0.15, -0.12, 0.0),
            geometry=geometry,
            target_forward_offset=0.45,
            min_travel_distance=0.20,
            max_lateral_error=0.05,
            max_heading_error=0.20,
        )
        misaligned = CoreEntryCheckResult(
            start=Pose2D(0.15, 0.25, -1.5708),
            end=Pose2D(0.31, -0.06, -1.5708),
            obstacle_end=Pose2D(0.15, -0.12, 0.0),
            geometry=geometry,
            target_forward_offset=0.45,
            min_travel_distance=0.20,
            max_lateral_error=0.05,
            max_heading_error=0.20,
        )

        self.assertTrue(passing.door_projection_clear)
        self.assertTrue(passing.entered_core)
        self.assertAlmostEqual(passing.forward_offset, 0.46, places=3)
        self.assertTrue(passing.ok)
        self.assertEqual(
            passing.output_line,
            "CORE ENTRY PASS forward_offset=0.460m travel=0.310m end=(0.150,-0.060,-1.571)",
        )
        self.assertFalse(not_far_enough.ok)
        self.assertFalse(obstacle_still_blocking.door_projection_clear)
        self.assertFalse(obstacle_still_blocking.ok)
        self.assertFalse(near_wall_offset.alignment_ok)
        self.assertFalse(near_wall_offset.ok)
        self.assertFalse(misaligned.alignment_ok)
        self.assertFalse(misaligned.ok)

    def test_mission_manager_waits_for_primary_complete_before_push_planning(self):
        mission_text = (ROOT / "src" / "factory_mission" / "factory_mission" / "mission_manager_node.py").read_text(
            encoding="utf-8"
        )
        state_machine_text = (ROOT / "src" / "factory_mission" / "factory_mission" / "state_machine.py").read_text(
            encoding="utf-8"
        )
        config_text = (ROOT / "src" / "factory_mission" / "config" / "mission_params.yaml").read_text(encoding="utf-8")

        self.assertLess(config_text.index("VERIFY_PRIMARY_COMPLETE"), config_text.index("PLAN_PUSH"))
        self.assertIn("PRIMARY_STATUS_TOPIC", mission_text)
        self.assertIn("/factory_vision/primary_targets", state_machine_text)
        self.assertIn("PRIMARY 5/5", state_machine_text)
        self.assertIn("waiting for PRIMARY 5/5 before push planning", state_machine_text)

    def test_factory_bringup_installs_motion_odom_check_entrypoint(self):
        setup_text = (ROOT / "src" / "factory_bringup" / "setup.py").read_text(encoding="utf-8")
        package_text = (ROOT / "src" / "factory_bringup" / "package.xml").read_text(encoding="utf-8")
        clearing_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "entry_clearing_check.py").read_text(
            encoding="utf-8"
        )
        core_entry_text = (ROOT / "src" / "factory_bringup" / "factory_bringup" / "core_entry_check.py").read_text(
            encoding="utf-8"
        )
        mission_manager_text = (
            ROOT / "src" / "factory_mission" / "factory_mission" / "mission_manager_node.py"
        ).read_text(encoding="utf-8")
        state_machine_text = (ROOT / "src" / "factory_mission" / "factory_mission" / "state_machine.py").read_text(
            encoding="utf-8"
        )

        self.assertIn("check_motion_odom = factory_bringup.motion_odom_check:main", setup_text)
        self.assertIn("check_entry_alignment = factory_bringup.entry_alignment_check:main", setup_text)
        self.assertIn("<exec_depend>geometry_msgs</exec_depend>", package_text)
        self.assertIn("<exec_depend>std_msgs</exec_depend>", package_text)
        self.assertIn("<exec_depend>nav_msgs</exec_depend>", package_text)
        self.assertIn("check_entry_clearing = factory_bringup.entry_clearing_check:main", setup_text)
        self.assertIn("check_core_entry = factory_bringup.core_entry_check:main", setup_text)
        self.assertIn("check_mission_gates = factory_bringup.mission_gate_check:main", setup_text)
        self.assertIn("<exec_depend>gazebo_msgs</exec_depend>", package_text)
        self.assertIn("push_until_cleared", clearing_text)
        self.assertIn("door_projection_clear", clearing_text)
        self.assertIn("stop_reason=", clearing_text)
        self.assertNotIn("node.push_for(args.push_duration)", clearing_text)
        self.assertIn("/factory_mission/clearing_status", clearing_text)
        self.assertIn("/factory_mission/core_entry_status", core_entry_text)
        self.assertIn("MissionGateStatus", mission_manager_text)
        self.assertIn("waiting for CORE ENTRY PASS before core scan", state_machine_text)

    def test_start_script_supports_clearing_local_spawn_without_nav2(self):
        from factory_bringup.push_prepare_spawn_args import build_spawn_args

        script = START_SCRIPT.read_text(encoding="utf-8")
        mission_config = ROOT / "src" / "factory_mission" / "config" / "mission_params.yaml"
        config_text = mission_config.read_text(encoding="utf-8")
        spawn_args = dict(item.split(":=", 1) for item in build_spawn_args(mission_config))

        self.assertIn("--clearing-local", script)
        self.assertIn("python3 -m factory_bringup.push_prepare_spawn_args", script)
        self.assertNotIn('launch_args+=("spawn_x:=0.15"', script)
        self.assertAlmostEqual(float(spawn_args["spawn_x"]), 0.15, places=3)
        self.assertAlmostEqual(float(spawn_args["spawn_y"]), 0.95, places=3)
        self.assertAlmostEqual(float(spawn_args["spawn_yaw"]), -1.5708, places=3)
        self.assertIn("push_prepare_distance: 0.55", config_text)

    def test_core_scan_points_face_each_core_apriltag_panel(self):
        import yaml

        expected_scan_points = [
            [0.15, -0.95, -1.5708],
            [1.00, -0.95, -1.5708],
            [0.45, -0.35, 3.1416],
            [0.75, -0.85, 0.00],
            [0.75, 0.20, 0.00],
        ]

        for config_path in (
            ROOT / "config" / "mission_params.yaml",
            ROOT / "src" / "factory_mission" / "config" / "mission_params.yaml",
        ):
            data = yaml.safe_load(config_path.read_text(encoding="utf-8"))
            self.assertEqual(data["navigation_goals"]["core_scan_points"], expected_scan_points)

        tag_map = yaml.safe_load(
            (ROOT / "src" / "factory_vision" / "config" / "tag_map.yaml").read_text(encoding="utf-8")
        )["apriltags"]
        tag_facing_scan_points = [
            expected_scan_points[0],
            expected_scan_points[1],
            expected_scan_points[3],
            expected_scan_points[4],
        ]
        for scan_point, tag_id in zip(tag_facing_scan_points, (11, 12, 13, 14)):
            scan_x, scan_y, scan_yaw = scan_point
            target_x, target_y, _ = tag_map[tag_id]["map_pose"]
            dx = target_x - scan_x
            dy = target_y - scan_y
            forward = math.cos(scan_yaw) * dx + math.sin(scan_yaw) * dy
            lateral = -math.sin(scan_yaw) * dx + math.cos(scan_yaw) * dy

            self.assertGreater(forward, 0.45)
            self.assertLess(abs(lateral), 0.06)

    def test_factory_vision_installs_core_marker_check_entrypoint(self):
        setup_text = (ROOT / "src" / "factory_vision" / "setup.py").read_text(encoding="utf-8")
        package_text = (ROOT / "src" / "factory_vision" / "package.xml").read_text(encoding="utf-8")
        vision_launch_text = (ROOT / "src" / "factory_vision" / "launch" / "vision.launch.py").read_text(
            encoding="utf-8"
        )
        apriltag_config = (ROOT / "src" / "factory_vision" / "config" / "apriltag_tags_36h11.yaml").read_text(
            encoding="utf-8"
        )
        rviz_text = (ROOT / "src" / "factory_description" / "rviz" / "competition.rviz").read_text(encoding="utf-8")
        apriltag_text = (ROOT / "src" / "factory_vision" / "factory_vision" / "apriltag_marker_node.py").read_text(encoding="utf-8")

        self.assertIn("core_marker_check = factory_vision.core_marker_check:main", setup_text)
        self.assertIn("config/apriltag_tags_36h11.yaml", setup_text)
        self.assertIn("<exec_depend>apriltag_msgs</exec_depend>", package_text)
        self.assertIn("<exec_depend>apriltag_ros</exec_depend>", package_text)
        self.assertIn("core_marker_mode", vision_launch_text)
        self.assertIn("require_core_entry_status", vision_launch_text)
        self.assertIn("ParameterValue(require_core_entry_status, value_type=bool)", vision_launch_text)
        self.assertIn('package="apriltag_ros"', vision_launch_text)
        self.assertIn("/camera/color/image_raw", vision_launch_text)
        self.assertIn("apriltag_tags_36h11.yaml", vision_launch_text)
        self.assertIn("/camera/color/camera_info", vision_launch_text)
        self.assertIn("ids: [11, 12, 13, 14]", apriltag_config)
        self.assertIn("size: 0.20", apriltag_config)
        self.assertIn("/factory_vision/core_target_markers", rviz_text)
        self.assertIn("load_core_targets", apriltag_text)
        self.assertIn("CoreTagDetectionTracker", apriltag_text)
        self.assertIn("core_entry_status_allows_detection", apriltag_text)
        self.assertIn('"CORE 0/4"', apriltag_text)
        self.assertIn("status_pub", apriltag_text)
        self.assertIn("detail_topic", apriltag_text)
        self.assertIn("stable_tag_ids", apriltag_text)
        self.assertIn("missing_tag_ids", apriltag_text)
        self.assertNotIn("detection.pose.pose.pose", apriltag_text)
        self.assertNotIn("TAG_CLASSES =", apriltag_text)

    def test_result_logger_reports_real_status_topics_instead_of_fixed_core_success(self):
        logger_text = (
            ROOT / "src" / "factory_mission" / "factory_mission" / "result_logger_node.py"
        ).read_text(encoding="utf-8")

        self.assertIn("create_subscription", logger_text)
        self.assertIn("CORE_TARGETS_STATUS_TOPIC", logger_text)
        self.assertIn("core_marker_count", logger_text)
        self.assertIn("Core markers detected: {core_count}", logger_text)
        self.assertNotIn('self.get_logger().info("Core markers detected: 4/4")', logger_text)
        self.assertNotIn('self.get_logger().info("CORE 4/4")', logger_text)

    def test_core_sign_textures_are_generated_from_real_apriltag_family_when_available(self):
        generator_text = (
            ROOT / "src" / "factory_gazebo" / "scripts" / "generate_rebuild_sign_textures.py"
        ).read_text(encoding="utf-8")

        self.assertIn("render_tag36h11", generator_text)
        self.assertIn("apriltag_to_image", generator_text)
        self.assertIn("fallback_tag_pattern", generator_text)

    def test_rviz_demo_config_shows_map_robot_marker_and_camera(self):
        rviz_text = (ROOT / "src" / "factory_description" / "rviz" / "competition.rviz").read_text(encoding="utf-8")
        launch_text = (ROOT / "src" / "factory_bringup" / "launch" / "bringup_competition.launch.py").read_text(
            encoding="utf-8"
        )
        package_text = (ROOT / "src" / "factory_bringup" / "package.xml").read_text(encoding="utf-8")

        self.assertIn("rviz_default_plugins/Map", rviz_text)
        self.assertIn("Value: /map", rviz_text)
        self.assertIn("rviz_default_plugins/RobotModel", rviz_text)
        self.assertIn("Value: /robot_description", rviz_text)
        self.assertIn("rviz_default_plugins/TF", rviz_text)
        self.assertIn("rviz_default_plugins/LaserScan", rviz_text)
        self.assertIn("Value: /scan", rviz_text)
        self.assertIn("rviz_default_plugins/MarkerArray", rviz_text)
        self.assertIn("Value: /factory_vision/core_target_markers", rviz_text)
        self.assertIn("rviz_default_plugins/Image", rviz_text)
        self.assertIn("Value: /camera/color/image_raw", rviz_text)
        self.assertIn("Fixed Frame: map", rviz_text)
        self.assertIn('DeclareLaunchArgument("use_rviz"', launch_text)
        self.assertIn('package="rviz2"', launch_text)
        self.assertIn("competition.rviz", launch_text)
        self.assertIn('DeclareLaunchArgument("require_core_entry_status"', launch_text)
        self.assertIn("<exec_depend>rviz2</exec_depend>", package_text)

    def test_subject_one_rule_alignment_keeps_scope_clean(self):
        rule_doc = (ROOT / "docs" / "科目一规则核对表.md").read_text(encoding="utf-8")
        progress_doc = (ROOT / "docs" / "项目技术路线与当前进度.md").read_text(encoding="utf-8")
        report_doc = (ROOT / "docs" / "技术实施报告_框架.md").read_text(encoding="utf-8")
        combined = "\n".join([rule_doc, progress_doc, report_doc])

        for scoring_item in (
            "环境构建与单车建图",
            "厂区走廊视觉识别",
            "核心区入口清障交互",
            "核心区标定与视觉识别",
            "方案创新性",
            "技术文档质量",
        ):
            self.assertIn(scoring_item, rule_doc)
        self.assertIn("不扩展其他赛项的附加执行机构", rule_doc)
        self.assertIn("不加入与事故勘探与清障无关的评分任务", rule_doc)
        self.assertIn("只面向科目一", combined)
        self.assertIn("只作为 ROS 单机建图导航", combined)
        for forbidden in ("科目" + "二", "激" + "光", "灭" + "火", "火" + "源"):
            self.assertNotIn(forbidden, combined)


if __name__ == "__main__":
    unittest.main()
