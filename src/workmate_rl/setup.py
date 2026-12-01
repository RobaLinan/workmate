from setuptools import setup

package_name = "workmate_rl"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/sim.launch.py", "launch/gazebo.launch.py"]),
        ("share/" + package_name + "/config", ["config/gazebo_controllers.yaml"]),
        ("share/" + package_name + "/worlds", ["worlds/empty.world"]),
        ("share/" + package_name + "/urdf", ["urdf/workmate_gazebo.urdf"]),
        ("share/" + package_name + "/rviz", ["rviz/workmate.rviz"]),
        (
            "share/" + package_name + "/models",
            [
                "models/workmate_height_safe.onnx",
                "models/workmate_height_safe.json",
                "models/workmate_height_servo1.onnx",
                "models/workmate_height_servo1.json",
                "models/workmate_height_lesson.onnx",
                "models/workmate_height_lesson.json",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Roba",
    maintainer_email="robalinan@gmail.com",
    description="WorkMate RL policy deployment and local sim",
    license="MIT",
    entry_points={
        "console_scripts": [
            "policy_node = workmate_rl.policy_node:main",
        ],
    },
)
