import re
import sys
import unittest
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "factory_vision"))

VISION_CONFIG = ROOT / "src" / "factory_vision" / "config" / "vision_params.yaml"
TEXTURE_SCRIPT = ROOT / "src" / "factory_gazebo" / "scripts" / "generate_rebuild_sign_textures.py"


class PrimaryDetectionTests(unittest.TestCase):
    def test_primary_config_loads_five_h1_to_h5_templates(self):
        from factory_vision.primary_detection import load_primary_vision_config

        config = load_primary_vision_config(VISION_CONFIG)

        self.assertEqual(config.image_topic, "/camera/color/image_raw")
        self.assertEqual(config.output_topic, "/factory_vision/primary_targets")
        self.assertEqual(config.debug_topic, "/factory_vision/debug_image")
        self.assertEqual(config.min_confirm_count, 3)
        self.assertEqual(config.expected_count, 5)
        self.assertEqual([template.code for template in config.templates], ["H1", "H2", "H3", "H4", "H5"])
        self.assertEqual(
            [template.display_name for template in config.templates],
            ["H1 fire", "H2 smoke", "H3 leak", "H4 electric", "H5 collapse"],
        )

    def test_primary_config_rgb_values_match_rebuild_texture_accents(self):
        from factory_vision.primary_detection import load_primary_vision_config

        config = load_primary_vision_config(VISION_CONFIG)
        script_text = TEXTURE_SCRIPT.read_text(encoding="utf-8")
        accent_by_code = {}
        pattern = re.compile(
            r'SignTexture\("(?P<code>H\d)",\s*"[^"]+",\s*"[^"]+",\s*"[^"]+",\s*\((?P<rgb>[^)]+)\)'
        )
        for match in pattern.finditer(script_text):
            accent_by_code[match.group("code")] = tuple(int(value.strip()) for value in match.group("rgb").split(","))

        self.assertEqual({template.code: template.rgb for template in config.templates}, accent_by_code)

    def test_synthetic_primary_image_detects_all_five_templates(self):
        from factory_vision.primary_detection import (
            build_synthetic_primary_image,
            detect_primary_templates,
            load_primary_vision_config,
        )

        config = load_primary_vision_config(VISION_CONFIG)
        image = build_synthetic_primary_image(config)
        detections = detect_primary_templates(image, config.templates, config.color_tolerance, config.min_area_px)

        self.assertEqual([detection.template.code for detection in detections], ["H1", "H2", "H3", "H4", "H5"])
        self.assertTrue(all(detection.area_px >= config.min_area_px for detection in detections))

    def test_small_color_noise_does_not_trigger_primary_detection(self):
        from factory_vision.primary_detection import detect_primary_templates, load_primary_vision_config

        config = load_primary_vision_config(VISION_CONFIG)
        image = np.full((160, 240, 3), (250, 248, 246), dtype=np.uint8)
        image[20:30, 20:30] = config.templates[0].bgr

        detections = detect_primary_templates(image, config.templates, config.color_tolerance, config.min_area_px)

        self.assertEqual(detections, [])

    def test_primary_confirmation_requires_three_frames_and_does_not_repeat(self):
        from factory_vision.primary_detection import (
            PrimaryRecognitionState,
            build_synthetic_primary_image,
            detect_primary_templates,
            load_primary_vision_config,
        )

        config = load_primary_vision_config(VISION_CONFIG)
        state = PrimaryRecognitionState(config.templates, min_confirm_count=3)
        image = build_synthetic_primary_image(config)
        detections = detect_primary_templates(image, config.templates, config.color_tolerance, config.min_area_px)

        self.assertEqual(state.update(detections), [])
        self.assertEqual(state.update(detections), [])
        confirmations = state.update(detections)
        repeated = state.update(detections)

        self.assertEqual([confirmation.output_line for confirmation in confirmations], [
            "[PRIMARY][1/5] H1 fire confirmed",
            "[PRIMARY][2/5] H2 smoke confirmed",
            "[PRIMARY][3/5] H3 leak confirmed",
            "[PRIMARY][4/5] H4 electric confirmed",
            "[PRIMARY][5/5] H5 collapse confirmed",
        ])
        self.assertEqual(repeated, [])
        self.assertTrue(state.is_complete)
        self.assertEqual(state.status_line(), "PRIMARY 5/5")


if __name__ == "__main__":
    unittest.main()
