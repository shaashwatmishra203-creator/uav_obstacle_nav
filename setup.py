import os
from glob import glob

from setuptools import setup

package_name = "uav_obstacle_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml", "SCOPE.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="shaash",
    maintainer_email="shaashwat2007@gmail.com",
    description="Lidar-based reactive obstacle navigation for a PX4 quadrotor.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gz_lidar_bridge = uav_obstacle_nav.gz_lidar_bridge:main",
            "offboard_navigator = uav_obstacle_nav.offboard_navigator:main",
        ],
    },
)
