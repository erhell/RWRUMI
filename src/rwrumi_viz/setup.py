from glob import glob

from setuptools import find_packages, setup

package_name = "rwrumi_viz"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.json")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RWR Team 4",
    maintainer_email="noreply@example.com",
    description="Supervisor of the teleop parts, Foxglove bridge (foxglove-sdk) and the Foxglove layout",
    license="MIT",
    entry_points={"console_scripts": ["foxglove_bridge = rwrumi_viz.foxglove_bridge:main",
                                      "supervisor = rwrumi_viz.supervisor:main"]},
)
