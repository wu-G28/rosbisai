import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "src" / "factory_gazebo" / "worlds" / "factory_rescue.world"


def _floats(text):
    return [float(value) for value in text.split()]


class FactoryWorldLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(WORLD).getroot()

    def _model(self, name):
        for model in self.root.findall(".//model"):
            if model.attrib.get("name") == name:
                return model
        self.fail(f"missing model {name}")

    def _link(self, model_name, link_name):
        model = self._model(model_name)
        for link in model.findall("link"):
            if link.attrib.get("name") == link_name:
                return link
        self.fail(f"missing link {model_name}/{link_name}")

    def _pose(self, node):
        pose = node.find("pose")
        if pose is None:
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        return _floats(pose.text)

    def _box_size(self, node):
        size = node.find(".//box/size")
        if size is None:
            self.fail(f"missing box size under {node.attrib.get('name')}")
        return _floats(size.text)

    def _assert_xyz(self, actual, expected, places=3):
        self.assertEqual(len(actual), len(expected))
        for got, want in zip(actual, expected):
            self.assertAlmostEqual(got, want, places=places)

    def test_outer_factory_floor_is_three_meter_square_centered_at_origin(self):
        floor = self._link("factory_floor", "floor")
        self._assert_xyz(self._box_size(floor.find("visual")), [3.0, 3.0, 0.02])
        self._assert_xyz(self._box_size(floor.find("collision")), [3.0, 3.0, 0.02])

    def test_core_area_tint_matches_reference_one_point_nine_meter_room(self):
        model = self._model("core_area_tint")
        self._assert_xyz(self._pose(model)[:3], [0.55, -0.55, 0.018])
        self._assert_xyz(self._box_size(model.find(".//visual")), [1.9, 1.9, 0.01])

    def test_core_internal_walls_are_ten_centimeters_thick_and_leave_half_meter_door(self):
        left_wall = self._link("core_walls_with_entry", "core_left_wall")
        top_left = self._link("core_walls_with_entry", "core_top_left_wall")
        top_right = self._link("core_walls_with_entry", "core_top_right_wall")

        self._assert_xyz(self._pose(left_wall)[:3], [-0.4, -0.55, 0.175])
        self._assert_xyz(self._box_size(left_wall.find("collision")), [0.10, 1.90, 0.35])
        self._assert_xyz(self._box_size(top_left.find("collision")), [0.30, 0.10, 0.35])
        self._assert_xyz(self._box_size(top_right.find("collision")), [1.10, 0.10, 0.35])

        left_edge = self._pose(top_left)[0] + self._box_size(top_left.find("collision"))[0] / 2.0
        right_edge = self._pose(top_right)[0] - self._box_size(top_right.find("collision"))[0] / 2.0
        self.assertAlmostEqual(right_edge - left_edge, 0.50, places=3)
        self.assertAlmostEqual((left_edge + right_edge) / 2.0, 0.15, places=3)

    def test_obstacle_start_area_and_markers_match_reference_layout(self):
        start = self._model("start_area_blue")
        self._assert_xyz(self._pose(start)[:3], [-0.95, -1.22, 0.016])
        self._assert_xyz(self._box_size(start.find(".//visual")), [1.0, 0.45, 0.01])

        obstacle = self._model("entry_obstacle_red_30cm")
        self._assert_xyz(self._pose(obstacle)[:3], [0.15, 0.55, 0.15])
        self._assert_xyz(self._box_size(obstacle.find(".//collision")), [0.30, 0.30, 0.30])

        expected_models = {
            "hazard_sign_h1_fire": [-1.464, -0.45, 0.20],
            "hazard_sign_h2_smoke": [-0.456, 0.29, 0.20],
            "hazard_sign_h3_leak": [-1.464, 1.05, 0.20],
            "hazard_sign_h4_electric": [-0.10, 1.464, 0.20],
            "hazard_sign_h5_collapse": [1.10, 1.464, 0.20],
            "core_sign_c1_tag11": [0.15, -1.464, 0.20],
            "core_sign_c2_tag12": [1.00, -1.464, 0.20],
            "core_sign_c3_tag13": [1.464, -0.85, 0.20],
            "core_sign_c4_tag14": [1.464, 0.20, 0.20],
        }
        for model_name, expected_pose in expected_models.items():
            self._assert_xyz(self._pose(self._model(model_name))[:3], expected_pose)

    def test_sign_panels_are_vertical_wall_attached_without_wall_penetration(self):
        panel_specs = {
            "hazard_sign_h1_fire": ("x_min", -1.47, [0.012, 0.22, 0.22]),
            "hazard_sign_h2_smoke": ("x_max", -0.45, [0.012, 0.22, 0.22]),
            "hazard_sign_h3_leak": ("x_min", -1.47, [0.012, 0.22, 0.22]),
            "hazard_sign_h4_electric": ("y_max", 1.47, [0.22, 0.012, 0.22]),
            "hazard_sign_h5_collapse": ("y_max", 1.47, [0.22, 0.012, 0.22]),
            "core_sign_c1_tag11": ("y_min", -1.47, [0.20, 0.012, 0.20]),
            "core_sign_c2_tag12": ("y_min", -1.47, [0.20, 0.012, 0.20]),
            "core_sign_c3_tag13": ("x_max", 1.47, [0.012, 0.20, 0.20]),
            "core_sign_c4_tag14": ("x_max", 1.47, [0.012, 0.20, 0.20]),
        }

        for model_name, (face, face_position, expected_size) in panel_specs.items():
            model = self._model(model_name)
            pose = self._pose(model)
            visual = model.find(".//visual")
            size = self._box_size(visual)
            self._assert_xyz(size, expected_size)
            self.assertGreaterEqual(pose[2] - size[2] / 2.0, 0.08)
            self.assertLessEqual(pose[2] + size[2] / 2.0, 0.31)

            if face == "x_min":
                self.assertAlmostEqual(pose[0] - size[0] / 2.0, face_position, places=3)
            elif face == "x_max":
                self.assertAlmostEqual(pose[0] + size[0] / 2.0, face_position, places=3)
            elif face == "y_min":
                self.assertAlmostEqual(pose[1] - size[1] / 2.0, face_position, places=3)
            elif face == "y_max":
                self.assertAlmostEqual(pose[1] + size[1] / 2.0, face_position, places=3)
            else:
                self.fail(f"unknown wall face {face}")


if __name__ == "__main__":
    unittest.main()
