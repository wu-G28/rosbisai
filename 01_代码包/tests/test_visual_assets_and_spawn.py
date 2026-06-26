import ast
import hashlib
import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "src" / "factory_gazebo" / "worlds" / "factory_rescue.world"
ROBOT = ROOT / "src" / "factory_description" / "urdf" / "rescue_robot.urdf.xacro"
ROBOT_GAZEBO_SDF = ROOT / "src" / "factory_description" / "sdf" / "rescue_robot_gazebo.sdf"
GAZEBO_LAUNCH = ROOT / "src" / "factory_gazebo" / "launch" / "gazebo_world.launch.py"
MISSION = ROOT / "config" / "mission_params.yaml"
SIGN_MODEL = ROOT / "src" / "factory_gazebo" / "models" / "c15_rebuild_signs"
TEXTURE_DIR = SIGN_MODEL / "materials" / "textures"
MATERIAL_SCRIPT = SIGN_MODEL / "materials" / "scripts" / "c15_rebuild_signs.material"


EXPECTED_SIGNS = {
    "hazard_sign_h1_fire": ("C15RebuildSigns/H1Fire", "h1_fire.bmp"),
    "hazard_sign_h2_smoke": ("C15RebuildSigns/H2Smoke", "h2_smoke.bmp"),
    "hazard_sign_h3_leak": ("C15RebuildSigns/H3Leak", "h3_leak.bmp"),
    "hazard_sign_h4_electric": ("C15RebuildSigns/H4Electric", "h4_electric.bmp"),
    "hazard_sign_h5_collapse": ("C15RebuildSigns/H5Collapse", "h5_collapse.bmp"),
    "core_sign_c1_tag11": ("C15RebuildSigns/C1Tag11", "c1_tag11.bmp"),
    "core_sign_c2_tag12": ("C15RebuildSigns/C2Tag12", "c2_tag12.bmp"),
    "core_sign_c3_tag13": ("C15RebuildSigns/C3Tag13", "c3_tag13.bmp"),
    "core_sign_c4_tag14": ("C15RebuildSigns/C4Tag14", "c4_tag14.bmp"),
}


def _floats(text):
    return [float(value) for value in text.split()]


def _xacro_properties():
    root = ET.parse(ROBOT).getroot()
    props = {}
    for node in root:
        if node.tag.endswith("property"):
            props[node.attrib["name"]] = float(node.attrib["value"])
    return props


def _model(root, name):
    for model in root.findall(".//model"):
        if model.attrib.get("name") == name:
            return model
    raise AssertionError(f"missing model {name}")


def _pose(node):
    pose = node.find("pose")
    if pose is None:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    return _floats(pose.text)


def _box_size(node):
    size = node.find(".//box/size")
    if size is None:
        raise AssertionError(f"missing box size under {node.attrib.get('name')}")
    return _floats(size.text)


class VisualAssetsAndSpawnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world_root = ET.parse(WORLD).getroot()
        cls.robot_root = ET.parse(ROBOT).getroot()
        cls.robot_sdf_root = ET.parse(ROBOT_GAZEBO_SDF).getroot()

    def test_all_sign_panels_reference_unique_gazebo_materials(self):
        material_names = []
        for model_name, (expected_material, _expected_texture) in EXPECTED_SIGNS.items():
            model = _model(self.world_root, model_name)
            material = model.find(".//visual/material/script/name")
            self.assertIsNotNone(material, f"{model_name} must use a script material")
            self.assertEqual(material.text, expected_material)
            material_names.append(material.text)

        self.assertEqual(len(material_names), 9)
        self.assertEqual(len(set(material_names)), 9)

    def test_generated_sign_textures_exist_and_are_all_different(self):
        hashes = []
        for _model_name, (_material, texture_name) in EXPECTED_SIGNS.items():
            texture = TEXTURE_DIR / texture_name
            self.assertTrue(texture.exists(), f"missing texture {texture_name}")
            self.assertGreater(texture.stat().st_size, 1024)
            hashes.append(hashlib.sha256(texture.read_bytes()).hexdigest())

        self.assertEqual(len(hashes), 9)
        self.assertEqual(len(set(hashes)), 9)

        material_text = MATERIAL_SCRIPT.read_text(encoding="utf-8")
        for expected_material, expected_texture in EXPECTED_SIGNS.values():
            self.assertIn(f"material {expected_material}", material_text)
            self.assertIn(f"texture {expected_texture}", material_text)

    def test_robot_base_link_visual_is_black_not_blue(self):
        base_link = self.robot_root.find("./link[@name='base_link']")
        self.assertIsNotNone(base_link)
        color = base_link.find("./visual/material/color")
        self.assertIsNotNone(color)

        rgba = _floats(color.attrib["rgba"])
        self.assertEqual(rgba, [0.02, 0.02, 0.02, 1.0])
        self.assertNotEqual(rgba[:3], [0.05, 0.25, 0.85])

    def test_robot_body_uses_visible_primitive_visuals_while_collision_stays_simple(self):
        base_link = self.robot_root.find("./link[@name='base_link']")
        self.assertIsNotNone(base_link)

        visuals = {visual.attrib.get("name"): visual for visual in base_link.findall("./visual")}
        self.assertGreaterEqual(len(visuals), 4)
        self.assertIn("lower_chassis", visuals)
        self.assertIn("upper_deck", visuals)
        self.assertIn("front_hood", visuals)

        for visual in visuals.values():
            self.assertIsNone(visual.find("./geometry/mesh"))

        full_box_visuals = [
            visual
            for visual in base_link.findall("./visual")
            if visual.find("./geometry/box") is not None
            and visual.find("./geometry/box").attrib.get("size") == "${base_length} ${base_width} ${base_height}"
        ]
        self.assertEqual(full_box_visuals, [])

        box_visuals = [visual for visual in visuals.values() if visual.find("./geometry/box") is not None]
        self.assertGreaterEqual(len(box_visuals), 4)

        collision_box = base_link.find("./collision/geometry/box")
        self.assertIsNotNone(collision_box)
        self.assertEqual(collision_box.attrib["size"], "${base_length} ${base_width} ${base_height}")

    def test_robot_appearance_v2_adds_cool_car_details_without_meshes(self):
        base_visuals = _visual_names(self.robot_root, "base_link")
        for expected in {
            "top_armor_panel",
            "front_face_panel",
            "left_side_panel",
            "right_side_panel",
            "screw_fl",
            "screw_fr",
            "screw_rl",
            "screw_rr",
        }:
            self.assertIn(expected, base_visuals)

        for link_name, prefix in (("left_wheel_link", "left"), ("right_wheel_link", "right")):
            wheel_visuals = _visual_names(self.robot_root, link_name)
            self.assertIn(f"{prefix}_tire", wheel_visuals)
            self.assertIn(f"{prefix}_rim_outer", wheel_visuals)
            self.assertIn(f"{prefix}_hub_center", wheel_visuals)

        camera_visuals = _visual_names(self.robot_root, "camera_link")
        self.assertIn("camera_case", camera_visuals)
        self.assertIn("camera_glass_panel", camera_visuals)
        self.assertIn("camera_lens", camera_visuals)

        lidar_visuals = _visual_names(self.robot_root, "lidar_link")
        self.assertIn("lidar_lower_body", lidar_visuals)
        self.assertIn("lidar_blue_ring", lidar_visuals)
        self.assertIn("lidar_upper_body", lidar_visuals)

        expected_links = {
            "front_led_bar_link",
            "left_side_led_link",
            "right_side_led_link",
            "lidar_platform_link",
            "left_wheel_hub_accent_link",
            "right_wheel_hub_accent_link",
            "camera_lens_accent_link",
            "camera_sensor_link",
            "lidar_blue_ring_accent_link",
        }
        actual_links = {link.attrib.get("name") for link in self.robot_root.findall("./link")}
        self.assertTrue(expected_links.issubset(actual_links))

        for link_name in ("base_link", "left_wheel_link", "right_wheel_link", "camera_link", "lidar_link"):
            for visual in self.robot_root.find(f"./link[@name='{link_name}']").findall("./visual"):
                self.assertIsNone(visual.find("./geometry/mesh"))

    def test_robot_visuals_have_explicit_materials_to_avoid_default_white_rendering(self):
        missing = []
        for link in self.robot_root.findall("./link"):
            link_name = link.attrib["name"]
            for visual in link.findall("./visual"):
                if visual.find("./material") is None:
                    missing.append((link_name, visual.attrib.get("name", "<unnamed>")))

        self.assertEqual(missing, [])

    def test_robot_links_have_gazebo_dark_material_overrides(self):
        materials = {}
        for gazebo in self.robot_root.findall("./gazebo"):
            reference = gazebo.attrib.get("reference")
            material = gazebo.find("material")
            if reference and material is not None:
                materials[reference] = material.text

        self.assertEqual(materials.get("base_link"), "Gazebo/Black")
        self.assertEqual(materials.get("push_plate_link"), "Gazebo/Black")
        self.assertEqual(materials.get("left_wheel_link"), "Gazebo/Black")
        self.assertEqual(materials.get("right_wheel_link"), "Gazebo/Black")
        self.assertEqual(materials.get("lidar_link"), "Gazebo/DarkGrey")
        self.assertEqual(materials.get("camera_link"), "Gazebo/DarkGrey")
        self.assertEqual(materials.get("front_led_bar_link"), "Gazebo/Blue")
        self.assertEqual(materials.get("left_side_led_link"), "Gazebo/Blue")
        self.assertEqual(materials.get("right_side_led_link"), "Gazebo/Blue")
        self.assertEqual(materials.get("lidar_platform_link"), "Gazebo/DarkGrey")
        self.assertEqual(materials.get("left_wheel_hub_accent_link"), "Gazebo/Blue")
        self.assertEqual(materials.get("right_wheel_hub_accent_link"), "Gazebo/Blue")
        self.assertEqual(materials.get("camera_lens_accent_link"), "Gazebo/Blue")
        self.assertEqual(materials.get("lidar_blue_ring_accent_link"), "Gazebo/Blue")

    def test_gazebo_sdf_robot_visuals_keep_materials_after_urdf_conversion(self):
        self.assertFalse(
            ROBOT_GAZEBO_SDF.read_text(encoding="utf-8").lstrip().startswith("<?xml"),
            "spawn_entity.py -file expects the SDF without an XML declaration",
        )

        missing = []
        material_names = set()
        for visual in self.robot_sdf_root.findall(".//visual"):
            material = visual.find("material")
            script_name = visual.find("material/script/name")
            if material is None or script_name is None:
                missing.append(visual.attrib.get("name", "<unnamed>"))
                continue
            material_names.add(script_name.text)
            self.assertIsNotNone(material.find("ambient"), visual.attrib.get("name"))
            self.assertIsNotNone(material.find("diffuse"), visual.attrib.get("name"))

        self.assertEqual(missing, [])
        self.assertTrue({"Gazebo/Black", "Gazebo/DarkGrey", "Gazebo/Blue"}.issubset(material_names))

    def test_diff_drive_publishes_dynamic_odom_tf(self):
        plugin = self.robot_root.find("./gazebo/plugin[@name='diff_drive']")
        self.assertIsNotNone(plugin)

        publish_odom = plugin.find("publish_odom")
        publish_odom_tf = plugin.find("publish_odom_tf")
        publish_wheel_tf = plugin.find("publish_wheel_tf")

        self.assertIsNotNone(publish_odom)
        self.assertEqual(publish_odom.text, "true")
        self.assertIsNotNone(publish_odom_tf)
        self.assertEqual(publish_odom_tf.text, "true")
        self.assertIsNotNone(publish_wheel_tf)
        self.assertEqual(publish_wheel_tf.text, "false")

    def test_wheel_axes_make_positive_cmd_vel_match_front_bumper_direction(self):
        left_axis = self.robot_root.find("./joint[@name='left_wheel_joint']/axis")
        right_axis = self.robot_root.find("./joint[@name='right_wheel_joint']/axis")

        self.assertIsNotNone(left_axis)
        self.assertIsNotNone(right_axis)
        self.assertEqual(left_axis.attrib["xyz"], "0 0 -1")
        self.assertEqual(right_axis.attrib["xyz"], "0 0 -1")

    def test_front_bumper_uses_visible_primitive_roller_not_mesh(self):
        push_plate = self.robot_root.find("./link[@name='push_plate_link']")
        self.assertIsNotNone(push_plate)

        visuals = {visual.attrib.get("name"): visual for visual in push_plate.findall("./visual")}
        collisions = {collision.attrib.get("name"): collision for collision in push_plate.findall("./collision")}
        self.assertEqual(set(visuals), {"front_bumper_roller"})
        self.assertEqual(set(collisions), {"bumper_center_collision", "bumper_left_arc_collision", "bumper_right_arc_collision"})

        visual = visuals["front_bumper_roller"]
        self.assertIsNone(visual.find("./geometry/mesh"))
        cylinder = visual.find("./geometry/cylinder")
        self.assertIsNotNone(cylinder)
        self.assertAlmostEqual(float(cylinder.attrib["radius"]), 0.035, places=3)
        self.assertAlmostEqual(float(cylinder.attrib["length"]), 0.34, places=3)
        origin = visual.find("origin")
        self.assertIsNotNone(origin)
        self.assertEqual(origin.attrib["rpy"], "1.5708 0 0")

        extents = [_collision_y_extent(collision) for collision in collisions.values()]
        total_width = max(high for _low, high in extents) - min(low for low, _high in extents)
        self.assertLessEqual(total_width, 0.40)
        self.assertGreaterEqual(total_width, 0.34)

        joint = self.robot_root.find("./joint[@name='push_plate_joint']/origin")
        self.assertIsNotNone(joint)
        joint_xyz = _floats(joint.attrib["xyz"])
        self.assertAlmostEqual(joint_xyz[0], 0.185, places=3)
        self.assertAlmostEqual(joint_xyz[2], 0.10, places=3)

        base_front_x = _xacro_properties()["base_length"] / 2.0
        rear_edges = [_collision_x_extent(collision, joint_xyz[0])[0] for collision in collisions.values()]
        self.assertLessEqual(min(rear_edges), base_front_x)

    def test_gazebo_spawn_pose_matches_start_goal_and_inside_start_area(self):
        launch_defaults = _launch_argument_defaults(GAZEBO_LAUNCH)
        spawn_x = float(launch_defaults["spawn_x"])
        spawn_y = float(launch_defaults["spawn_y"])
        spawn_z = float(launch_defaults["spawn_z"])
        spawn_yaw = float(launch_defaults["spawn_yaw"])
        start_x, start_y, start_yaw = _navigation_start(MISSION)

        self.assertAlmostEqual(spawn_x, start_x, places=3)
        self.assertAlmostEqual(spawn_y, start_y, places=3)
        self.assertAlmostEqual(spawn_z, 0.01, places=3)
        self.assertAlmostEqual(spawn_yaw, start_yaw, places=3)

        start_area = _model(self.world_root, "start_area_blue")
        start_pose = _pose(start_area)
        size = _box_size(start_area.find(".//visual"))
        self.assertGreaterEqual(spawn_x, start_pose[0] - size[0] / 2.0)
        self.assertLessEqual(spawn_x, start_pose[0] + size[0] / 2.0)
        self.assertGreaterEqual(spawn_y, start_pose[1] - size[1] / 2.0)
        self.assertLessEqual(spawn_y, start_pose[1] + size[1] / 2.0)

        launch_text = GAZEBO_LAUNCH.read_text(encoding="utf-8")
        for argument_name in ("spawn_x", "spawn_y", "spawn_z", "spawn_yaw"):
            self.assertIn(f'LaunchConfiguration("{argument_name}")', launch_text)
        self.assertIn('"sdf" / "rescue_robot_gazebo.sdf"', launch_text)
        self.assertIn('"-file"', launch_text)


def _spawn_entity_arguments(path):
    text = path.read_text(encoding="utf-8")
    match = re.search(r"arguments=(\[[^\]]+\])", text, re.S)
    if match is None:
        raise AssertionError("spawn_entity.py arguments list not found")
    return ast.literal_eval(match.group(1))


def _launch_argument_defaults(path):
    text = path.read_text(encoding="utf-8")
    return dict(re.findall(r'DeclareLaunchArgument\("([^"]+)",\s*default_value="([^"]+)"', text))


def _navigation_start(path):
    text = path.read_text(encoding="utf-8")
    match = re.search(r"start:\s*\[([^\]]+)\]", text)
    if match is None:
        raise AssertionError("navigation_goals.start not found")
    return [float(value.strip()) for value in match.group(1).split(",")]


def _rpy_yaw(origin):
    if origin is None or "rpy" not in origin.attrib:
        return 0.0
    return _floats(origin.attrib["rpy"])[2]


def _collision_y_extent(collision):
    origin = collision.find("origin")
    y = 0.0 if origin is None or "xyz" not in origin.attrib else _floats(origin.attrib["xyz"])[1]
    size = _box_size_tokens(collision.find("./geometry/box").attrib["size"])
    yaw = abs(_rpy_yaw(origin))
    half_y = abs(size[1] * __import__("math").cos(yaw)) / 2.0 + abs(size[0] * __import__("math").sin(yaw)) / 2.0
    return y - half_y, y + half_y


def _collision_x_extent(collision, joint_x):
    origin = collision.find("origin")
    x = 0.0 if origin is None or "xyz" not in origin.attrib else _floats(origin.attrib["xyz"])[0]
    size = _box_size_tokens(collision.find("./geometry/box").attrib["size"])
    yaw = abs(_rpy_yaw(origin))
    half_x = abs(size[0] * __import__("math").cos(yaw)) / 2.0 + abs(size[1] * __import__("math").sin(yaw)) / 2.0
    return joint_x + x - half_x, joint_x + x + half_x


def _box_size_tokens(text):
    props = _xacro_properties()
    values = []
    for token in text.split():
        match = re.fullmatch(r"\$\{([^}]+)\}", token)
        values.append(props[match.group(1)] if match else float(token))
    return values


def _visual_names(root, link_name):
    link = root.find(f"./link[@name='{link_name}']")
    if link is None:
        raise AssertionError(f"missing link {link_name}")
    return {visual.attrib.get("name") for visual in link.findall("./visual")}


if __name__ == "__main__":
    unittest.main()
