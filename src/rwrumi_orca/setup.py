from setuptools import find_packages, setup

package_name = "rwrumi_orca"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RWR Team 4",
    maintainer_email="noreply@example.com",
    description="ORCA hand driver on the provided orca_core",
    license="MIT",
    entry_points={"console_scripts": [
        "orca_node = rwrumi_orca.orca_node:main",
    ]},
)
