from glob import glob

from setuptools import setup

package_name = "rover_estimation"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "pyyaml"],
    zip_safe=True,
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "estimator_node = rover_estimation.estimator_node:main",
    ]},
)
