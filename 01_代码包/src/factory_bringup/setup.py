from setuptools import setup

package_name = "factory_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/bringup_competition.launch.py"]),
        (f"share/{package_name}/scripts", ["scripts/check_rebuild_env.sh"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Li Kang",
    maintainer_email="likang@example.com",
    description="Top-level launch and checks for the C15 rebuild submission entrypoint.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "check_sim_topics = factory_bringup.sim_topic_check:main",
            "check_motion_odom = factory_bringup.motion_odom_check:main",
            "check_entry_alignment = factory_bringup.entry_alignment_check:main",
            "check_entry_clearing = factory_bringup.entry_clearing_check:main",
            "check_core_entry = factory_bringup.core_entry_check:main",
            "check_core_scan = factory_bringup.core_scan_check:main",
            "check_nav_entry = factory_bringup.nav_entry_check:main",
            "check_mission_gates = factory_bringup.mission_gate_check:main",
            "run_task_chain = factory_bringup.task_chain:main",
        ],
    },
)
