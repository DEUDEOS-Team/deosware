from setuptools import find_packages, setup

package_name = "deos_behavior_planner"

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
    description="DEOS Planning Layer: 3D LiCam-Powered Behavior, Velocity, Avoidance & Signal Planner",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "behavior_planner_node = deos_behavior_planner.behavior_planner_node:main",
        ],
    },
)
