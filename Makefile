.PHONY: build-ros test-ros test-firmware build-firmware build-imu build-web test-all build-all

ROS_SETUP := /opt/ros/jazzy/setup.bash

build-ros:
	bash -c 'source $(ROS_SETUP) && cd ros2_ws && colcon build --symlink-install'

test-ros:
	cd ros2_ws && PYTHONPATH=src/agv_hardware:src/agv_perception:src/agv_control:src/agv_mission \
		pytest -v src/agv_hardware/test src/agv_perception/test src/agv_control/test src/agv_mission/test

test-firmware:
	cd firmware && pio test -e native

build-firmware:
	cd firmware && pio run -e megaatmega2560

build-imu:
	cd firmware_imu && pio run

build-web:
	cd dashboard/frontend && npm run build

test-all: test-firmware test-ros

build-all: build-firmware build-imu build-ros build-web
