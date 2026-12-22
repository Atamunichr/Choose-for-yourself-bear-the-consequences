from setuptools import setup

name = "lk_lidar_v2"

setup(
    name=name,
    version="2.0.0",
    packages=[name, name+".mapping"],
    package_data={name: ["viewer.html", "records_viewer.html"], name+".mapping": ["map.html", "library.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/launch", ["launch/lk_mapping.launch.py"]),
        ("share/" + name + "/config", ["config/lk_mapping.yaml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=False,
    maintainer="LK",
    maintainer_email="lk@example.invalid",
    description="MentorPi LaserScan sector observations and offline analysis",
    license="LicenseRef-Unspecified",
    entry_points={
        "console_scripts": [
            "map_replay = lk_lidar_v2.mapping.replay:main",
            "map_view = lk_lidar_v2.mapping.live:main",
            "sectors = lk_lidar_v2.node:main",
            "offline = lk_lidar_v2.offline:main",
            "align = lk_lidar_v2.calibration:main",
            "field_report = lk_lidar_v2.records:main",
            "field_inspect = lk_lidar_v2.inspect_ros:main",
        ],
    },
)
