from setuptools import setup

package_name = "so101_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "obstacles = so101_perception.obstacles:main",
            "calibrate = so101_perception.calibrate:calibrate",
            "make_tag = so101_perception.calibrate:make_tag",
        ],
    },
)
