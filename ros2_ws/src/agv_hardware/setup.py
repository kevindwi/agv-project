from setuptools import find_packages, setup

package_name = "agv_hardware"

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
    description="Hardware drivers and odometry for AGV",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "camera_node = agv_hardware.nodes.camera_node:main",
            "base_driver_node = agv_hardware.nodes.base_driver_node:main",
            "imu_bridge_node = agv_hardware.nodes.imu_bridge_node:main",
            "odometry_node = agv_hardware.nodes.odometry_node:main",
        ],
    },
)
