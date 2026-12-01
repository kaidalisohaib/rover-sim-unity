from glob import glob

from setuptools import setup

package_name = "rover_sim_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="McGill Robotics rover sim",
    maintainer_email="rover-sim@example.com",
    description="Launch files for the ROS side of the Unity rover sim.",
    license="MIT",
)
