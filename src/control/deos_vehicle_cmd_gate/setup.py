from setuptools import find_packages, setup

package_name = "deos_vehicle_cmd_gate"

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
    description="DEOS Control Layer: Autoware-Style Vehicle Command Gate",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "vehicle_cmd_gate_node = deos_vehicle_cmd_gate.vehicle_cmd_gate_node:main",
        ],
    },
)
