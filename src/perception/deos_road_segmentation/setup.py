from setuptools import find_packages, setup

package_name = "deos_road_segmentation"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DEOS Team",
    maintainer_email="ardaefe.yilmaz@deu.edu.tr",
    description="DEOS Perception Layer: Hailo-8 YOLOv8-seg Road Segmentation & Shared Hailo Executor",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "road_segmentation_node = deos_road_segmentation.road_segmentation_node:main",
            "hailo_perception_pipeline_node = deos_road_segmentation.hailo_perception_pipeline_node:main",
        ],
    },
)
