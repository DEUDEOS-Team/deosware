import os
from glob import glob
from setuptools import find_packages, setup

package_name = "deos_localization_fusion"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DEOS Team",
    maintainer_email="ardaefe.yilmaz@deu.edu.tr",
    description="DEOS Localization Layer: GNSS + STM32 IMU + Wheel Twist EKF & Odometry Selector",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "odom_selector_node = deos_localization_fusion.odom_selector_node:main",
        ],
    },
)
