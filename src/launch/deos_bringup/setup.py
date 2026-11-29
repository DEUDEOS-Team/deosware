from glob import glob
import os

from setuptools import find_packages, setup

package_name = "deos_bringup"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aaltindas",
    maintainer_email="aaltindas.work@gmail.com",
    description="Autoware-style modular launch bringup for the DEOS autonomous vehicle stack.",
    license="Apache-2.0",
)
