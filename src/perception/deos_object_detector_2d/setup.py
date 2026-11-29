import os
from glob import glob
from setuptools import find_packages, setup

package_name = "deos_object_detector_2d"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DEOS Team",
    maintainer_email="ardaefe.yilmaz@deu.edu.tr",
    description="DEOS Perception Layer: Hailo-8 YOLOv8 2D Object, Sign & Traffic Light Detector",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "yolo_detector_2d_node = deos_object_detector_2d.yolo_detector_2d_node:main",
        ],
    },
)
