from setuptools import setup

name = "lk_lidar_v2"

setup(
    name=name,
    version="2.0.0",
    packages=[name],
    package_data={name: ["viewer.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=False,
    maintainer="LK",
    maintainer_email="lk@example.invalid",
    description="MentorPi LaserScan sector observations and offline analysis",
    license="LicenseRef-Unspecified",
    entry_points={
        "console_scripts": [
            "sectors = lk_lidar_v2.node:main",
            "offline = lk_lidar_v2.offline:main",
            "align = lk_lidar_v2.calibration:main",
        ],
    },
)
