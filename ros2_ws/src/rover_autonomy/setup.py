from glob import glob

from setuptools import setup

package_name = "rover_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/behavior_trees", glob("behavior_trees/*.xml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "planning_map = rover_autonomy.planning_map:main",
        "mission_node = rover_autonomy.mission_node:main",
        "depth_obstacles = rover_autonomy.depth_obstacles:main",
        "scan_upright = rover_autonomy.scan_upright:main",
        "escape = rover_autonomy.escape:main",
        "people = rover_autonomy.people:main",
    ]},
)
