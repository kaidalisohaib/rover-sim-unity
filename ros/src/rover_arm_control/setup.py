from setuptools import setup

package_name = "rover_arm_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="McGill Robotics rover sim",
    maintainer_email="rover-sim@example.com",
    description="FollowJointTrajectory and GripperCommand action servers for the rover arm.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm_action_server = rover_arm_control.arm_action_server:main",
        ],
    },
)
