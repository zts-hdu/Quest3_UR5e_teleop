from glob import glob
from setuptools import find_packages, setup


package_name = "quest3_ur5e_teleop"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/web", glob("web/*")),
        ("share/" + package_name + "/tools", glob("tools/*")),
    ],
    install_requires=["setuptools", "aiohttp", "numpy"],
    zip_safe=True,
    maintainer="quest_ur5e_ws maintainers",
    maintainer_email="maintainer@example.com",
    description="Quest 3 WebXR WebSocket bridge for UR5e MoveIt Servo",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "quest3_ur5e_bridge = quest3_ur5e_teleop.bridge_node:main",
            "quest3_ur5e_gripper_diag = quest3_ur5e_teleop.gripper_diag:main",
        ],
    },
)
