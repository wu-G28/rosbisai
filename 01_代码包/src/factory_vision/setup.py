from setuptools import setup

package_name = "factory_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/vision.launch.py"]),
        (
            f"share/{package_name}/config",
            [
                "config/vision_params.yaml",
                "config/class_names.yaml",
                "config/tag_map.yaml",
                "config/apriltag_tags_36h11.yaml",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Li Kang",
    maintainer_email="likang@example.com",
    description="Template vision, target tracking, AprilTag fusion, and RViz marker output for C15.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "sensor_topic_relay_node = factory_vision.sensor_topic_relay_node:main",
            "primary_detector_node = factory_vision.primary_detector_node:main",
            "primary_test_image_publisher = factory_vision.primary_test_image_publisher:main",
            "core_marker_check = factory_vision.core_marker_check:main",
            "apriltag_marker_node = factory_vision.apriltag_marker_node:main",
            "core_marker_demo_node = factory_vision.core_marker_demo_node:main",
        ],
    },
)
