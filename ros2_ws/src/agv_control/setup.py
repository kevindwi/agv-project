from setuptools import find_packages, setup

package_name = "agv_control"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="kevin",
    maintainer_email="kevin@todo.todo",
    description="Supervisor, velocity multiplexer, and motion control behaviors for AGV",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "agv_supervisor_node = agv_control.nodes.agv_supervisor_node:main",
            "cmd_vel_mux_node = agv_control.nodes.cmd_vel_mux_node:main",
            "motion_controller_node = agv_control.nodes.motion_controller_node:main",
            "goal_follower_node = agv_control.optional.goal_follower_node:main",
        ],
    },
)
