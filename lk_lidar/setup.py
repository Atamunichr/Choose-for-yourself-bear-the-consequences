from setuptools import setup

setup(name="lk_lidar", version="0.1.0", packages=["lk_lidar"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/lk_lidar"]),
                  ("share/lk_lidar", ["package.xml"])],
      install_requires=["setuptools", "PyYAML"],
      entry_points={"console_scripts": ["sectors = lk_lidar.node:main",
                                        "offline = lk_lidar.offline:main"]})
