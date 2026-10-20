SHELL := /bin/zsh
.DEFAULT_GOAL := help

.PHONY: help build test headless gazebo-gui motion-test-gui python-gui field

help:
	@printf '%s\n' \
	  'Target yang tersedia:' \
	  '  make build       Build package ROS 2 my_robot' \
	  '  make test        Jalankan unit test checkpoint gate' \
	  '  make headless    Jalankan robot + Gazebo tanpa GUI Gazebo' \
	  '  make gazebo-gui  Jalankan robot + GUI Gazebo' \
	  '  make motion-test-gui Jalankan loop tes gerak di Gazebo + dashboard' \
	  '  make python-gui  Jalankan dashboard monitor Python (Tkinter)' \
	  '  make field       Jalankan world lapangan tanpa robot'

build:
	source /opt/ros/jazzy/setup.zsh && cd ros2_ws && colcon build --packages-select my_robot

test:
	source /opt/ros/jazzy/setup.zsh && cd ros2_ws/src/my_robot && PYTHONPATH=.:$$PYTHONPATH /usr/bin/python3 -m unittest discover -s test -p 'test_*.py' -v

headless:
	./scripts/run_asv_robot.zsh

gazebo-gui:
	./scripts/run_asv_robot.zsh gui:=true

motion-test-gui:
	./scripts/run_asv_robot.zsh gui:=true enable_mission_controller:=false enable_motion_test:=true

python-gui: build
	./scripts/run_asv_python_gui.zsh

field:
	./scripts/run_asv_field.zsh
