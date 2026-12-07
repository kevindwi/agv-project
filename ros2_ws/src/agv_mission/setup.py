from setuptools import find_packages, setup

package_name = "agv_mission"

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
    description="Topological mission planner and FSM for AGV",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_node = agv_mission.nodes.mission_node:main",
        ],
    },
)
