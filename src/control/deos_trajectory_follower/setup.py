from setuptools import find_packages, setup

package_name = "deos_trajectory_follower"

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
    description="DEOS Control Layer: Road Centerline Lateral & Longitudinal Reference Follower",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "lane_follower_node = deos_trajectory_follower.lane_follower_node:main",
        ],
    },
)
