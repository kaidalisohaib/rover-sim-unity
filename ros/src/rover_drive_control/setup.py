from setuptools import setup

package_name = "rover_drive_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/drive.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="McGill Robotics rover sim",
    maintainer_email="rover-sim@example.com",
    description="Drive controller: /cmd_vel to wheel speeds and steering angles, and wheel odometry.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "drive_controller = rover_drive_control.drive_controller:main",
        ],
    },
)
