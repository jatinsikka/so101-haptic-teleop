from glob import glob

from setuptools import setup

package_name = "so101_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "so101_driver = so101_teleop.so101_driver:main",
            "teleop = so101_teleop.teleop:main",
            "hapkit = so101_teleop.hapkit:main",
            "camera = so101_teleop.camera:main",
            "wall_metrics = so101_teleop.wall_metrics:main",
            "find_ports = so101_teleop.tools:find_ports",
            "find_cameras = so101_teleop.tools:find_cameras",
            "release = so101_teleop.tools:release",
            "tune = so101_teleop.tune:main",
            "servo_sweep = so101_teleop.servo_sweep:main",
            "trial_logger = so101_teleop.trial_logger:main",
            "hapkit_bridge = so101_teleop.hapkit_bridge:main",
        ],
    },
)
