from setuptools import setup

setup(
    name="pib_joint_curve",
    version="0.1",
    description="Joint and motor angle tables shared by the pib API and driver",
    packages=["pib_joint_curve"],
    package_dir={"pib_joint_curve": "."},
)
