from glob import glob

from setuptools import find_packages, setup

package_name = "skill_runner"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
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
    description="Runs Skill Lab skills through /apply_joint_trajectory",
    license="MIT",
    entry_points={"console_scripts": ["skill_runner = skill_runner.node:main"]},
)
