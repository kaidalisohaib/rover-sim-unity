from setuptools import setup

package_name = "rover_sim_tools"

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
    description="Helper nodes and CLIs for the Unity rover sim.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ground_truth_localization = rover_sim_tools.ground_truth_localization:main",
            "fake_esc = rover_sim_tools.fake_esc:main",
            "sim_camera_server = rover_sim_tools.sim_camera_server:main",
            "sim_check = rover_sim_tools.sim_check:main",
            "referee_cli = rover_sim_tools.referee_cli:main",
            "primitive_demo = rover_sim_tools.primitive_demo:main",
            "mqtt_gamepad_cli = rover_sim_tools.mqtt_gamepad_cli:main",
        ],
    },
)
