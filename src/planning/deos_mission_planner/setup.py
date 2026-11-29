from setuptools import find_packages, setup

package_name = "deos_mission_planner"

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
    description="DEOS Planning Layer: GeoJSON Mission & Centerline Dijkstra Global Route Planner",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_planner_node = deos_mission_planner.mission_planner_node:main",
        ],
    },
)
