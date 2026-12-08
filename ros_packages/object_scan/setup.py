from glob import glob

from setuptools import find_packages, setup

package_name = "object_scan"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"object_scan": ["vendor/three/*", "vendor/three/addons/*/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pib.rocks",
    maintainer_email="info@pib.rocks",
    description="Guided object scan with the OAK-D Lite",
    license="MIT",
    entry_points={"console_scripts": ["object_scan = object_scan.node:main",
                                      "object_scan_laptop = object_scan.laptop:main"]},
)
