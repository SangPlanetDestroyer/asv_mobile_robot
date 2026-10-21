SHELL := /bin/zsh
# Lapangan arena: left (default) atau right (cermin), mis. make rviz FIELD=right
FIELD ?= left
# Tampilan awal RViz: top (2D, default), orbit (3D seluruh lapangan), follow (3D mengikuti robot)
VIEW ?= top
.DEFAULT_GOAL := help

.PHONY: help build test headless gazebo-gui rviz motion-test-gui python-gui field \
	lab-build lab-test lab-run lab-suite lab-analyze lab-stream

help:
	@printf '%s\n' \
	  'Target yang tersedia:' \
	  '  make build       Build package ROS 2 my_robot' \
	  '  make test        Jalankan unit test checkpoint gate' \
	  '  make headless    Jalankan robot + Gazebo tanpa GUI Gazebo' \
	  '  make gazebo-gui  Jalankan robot + GUI Gazebo' \
	  '  make rviz        Jalankan robot + GUI Gazebo + RViz (konfigurasi rviz/asv.rviz)' \
	  '  make motion-test-gui Jalankan loop tes gerak di Gazebo + dashboard' \
	  '  make python-gui  Jalankan dashboard monitor Python (Tkinter)' \
	  '  make field       Jalankan world lapangan tanpa robot' \
	  '  (headless, gazebo-gui, rviz menerima FIELD=right; rviz juga VIEW=orbit|follow untuk tampilan 3D)' \
	  '' \
	  'Lab simulasi (Docker, merekam + menganalisis otomatis, lihat sim_lab/README.md):' \
	  '  make lab-build                       Build image lab (sekali)' \
	  '  make lab-test                        Unit test di container' \
	  '  make lab-run NAME=x [ARGS="..."]      Satu skenario, mis. ARGS="--duration 120 --gates G01-G03" atau ARGS="--field right"' \
	  '  make lab-suite [TAG=x]               7 skenario regresi + tabel hasil' \
	  '  make lab-analyze NAME=x [GATES=A-B] [MISSION=1]  Ulangi analisis run yang sudah ada' \
	  '  make lab-stream [NAME=x] [PORT=8081] Simulasi terbaik + live view MJPEG di http://<server>:PORT/'

build:
	source /opt/ros/jazzy/setup.zsh && cd ros2_ws && colcon build --packages-select my_robot

test:
	source /opt/ros/jazzy/setup.zsh && cd ros2_ws/src/my_robot && PYTHONPATH=.:$$PYTHONPATH /usr/bin/python3 -m unittest discover -s test -p 'test_*.py' -v

headless:
	./scripts/run_asv_robot.zsh field:=$(FIELD)

gazebo-gui:
	./scripts/run_asv_robot.zsh gui:=true field:=$(FIELD)

rviz:
	./scripts/run_asv_robot.zsh gui:=true rviz:=true field:=$(FIELD) view:=$(VIEW)

motion-test-gui:
	./scripts/run_asv_robot.zsh gui:=true enable_mission_controller:=false enable_motion_test:=true

python-gui: build
	./scripts/run_asv_python_gui.zsh

field:
	./scripts/run_asv_field.zsh

# Lab simulasi memakai skrip bash + Docker, bukan ROS di host.
lab-%: SHELL := /bin/bash

lab-build:
	sim_lab/lab.sh build

lab-test:
	sim_lab/lab.sh test

lab-run:
	@test -n "$(NAME)" || { echo 'pakai: make lab-run NAME=<nama> [ARGS="--duration 120"]'; exit 1; }
	sim_lab/lab.sh run $(NAME) $(ARGS)

lab-suite:
	sim_lab/suite.sh $(TAG)

lab-analyze:
	@test -n "$(NAME)" || { echo 'pakai: make lab-analyze NAME=<nama> [GATES=G04-G07]'; exit 1; }
	sim_lab/lab.sh analyze $(if $(GATES),--gates $(GATES)) $(if $(MISSION),--mission) $(NAME)

lab-stream:
	sim_lab/lab.sh run $(or $(NAME),live) --stream $(or $(PORT),8081) --duration $(or $(DURATION),600) $(ARGS)
