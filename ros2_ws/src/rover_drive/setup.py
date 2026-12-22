from glob import glob

from setuptools import setup

package_name = "rover_drive"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".vendor", package_name + ".vendor.dynamixel_sdk"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.xml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools", "pyserial", "pyyaml"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "drive_node = rover_drive.drive_node:main",
        "station_link = rover_drive.station_link:main",
        "scout_station = rover_drive.scout_station:main",
        "dxl_check = rover_drive.dxl_check:main",
        "dxl_direction_test = rover_drive.dxl_direction_test:main",
        "pico_battery = rover_drive.pico_battery:main",
        "video_link = rover_drive.video_link:main",
        "run_recorder = rover_drive.run_recorder:main",
            "clip_recorder = rover_drive.clip_recorder:main",
    ]},
)
