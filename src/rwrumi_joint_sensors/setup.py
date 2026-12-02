from glob import glob

from setuptools import find_packages, setup

package_name = "rwrumi_joint_sensors"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RWR Team 4",
    maintainer_email="noreply@example.com",
    description="Glove joint sensor driver (XIAO sensor hub over USB serial)",
    license="MIT",
    entry_points={"console_scripts": ["glove_node = rwrumi_joint_sensors.glove_node:main"]},
)
