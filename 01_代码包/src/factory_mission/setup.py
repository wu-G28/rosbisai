from setuptools import setup

package_name = "factory_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/mission.launch.py"]),
        (f"share/{package_name}/config", ["config/mission_params.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Li Kang",
    maintainer_email="likang@example.com",
    description="C15 mission state machine and physics-only clearing control.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_manager_node = factory_mission.mission_manager_node:main",
            "push_controller_node = factory_mission.push_controller_node:main",
            "result_logger_node = factory_mission.result_logger_node:main",
        ],
    },
)

