from setuptools import setup

setup(
    name="rover_scout",
    version="0.1.0",
    packages=["rover_scout", "v22_scout"],
    package_data={"v22_scout": ["calibration.json", "energy.csv"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rover_scout"]),
        ("share/rover_scout", ["package.xml", "SOURCE.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    tests_require=["pytest"],
    entry_points={"console_scripts": ["scout_bridge = rover_scout.node:main"]},
)
