SHELL := /bin/zsh
# Variabel yang bisa diganti di baris perintah, mis. make rviz FIELD=right VIEW=orbit
# FIELD: lapangan arena, left atau right (cermin)
FIELD ?= left
# VIEW: tampilan awal RViz, top (2D), orbit (3D seluruh lapangan) atau follow (3D mengikuti robot)
VIEW ?= top
# ROUTE: route_guidance controller, true = seluruh misi G01-G13, false = murni vision
ROUTE ?= true
.DEFAULT_GOAL := help

.PHONY: help build test headless gazebo-gui rviz motion-test-gui python-gui field \
	lab-build lab-test lab-run lab-suite lab-analyze lab-stream

# help hanya mencetak teks, jadi tidak memerlukan zsh
help: SHELL := /bin/sh
help:
	@printf '%s\n' \
	  'Robot (ROS 2 di host, lewat scripts/run_asv_robot.zsh):' \
	  '  make build           Build package ROS 2 my_robot' \
	  '  make test            Jalankan semua unit test package my_robot' \
	  '  make headless        Robot + Gazebo tanpa GUI Gazebo' \
	  '  make gazebo-gui      Robot + GUI Gazebo' \
	  '  make rviz            Robot + GUI Gazebo + RViz (rviz/asv.rviz)' \
	  '  make motion-test-gui Loop tes gerak di Gazebo + dashboard (tanpa mission controller)' \
	  '  make python-gui      Dashboard monitor Python (Tkinter); jalankan setelah simulasi berjalan' \
	  '  make field           World lapangan tanpa robot' \
	  '' \
	  'Variabel untuk headless, gazebo-gui, rviz (contoh: make rviz FIELD=right VIEW=orbit):' \
	  '  FIELD=left|right     Lapangan arena (default left; right = cermin, warna tertukar sisi)' \
	  '  ROUTE=true|false     Seluruh misi G01-G13 dengan route guidance (default true); false = murni vision' \
	  '  VIEW=top|orbit|follow  Tampilan awal RViz, hanya make rviz (2D atas, 3D seluruh lapangan, 3D mengikuti robot)' \
	  '' \
	  'Lab simulasi (Docker, merekam + menganalisis otomatis, lihat sim_lab/README.md):' \
	  '  make lab-build                       Build image lab (sekali)' \
	  '  make lab-test                        Unit test di container' \
	  '  make lab-run NAME=x [ARGS="..."]      Satu skenario; ARGS diteruskan ke sim_lab/lab.sh run, mis.' \
	  '                                        ARGS="--duration 300 --params route_guidance=true" (seluruh misi)' \
	  '                                        ARGS="--field right --duration 300 --params route_guidance=true"' \
	  '                                        ARGS="--duration 120 --gates G01-G03"' \
	  '  make lab-suite [TAG=x]               7 skenario regresi segmen G01-G10 (lapangan kiri) + tabel hasil' \
	  '  make lab-analyze NAME=x [GATES=A-B] [MISSION=1]  Ulangi analisis run yang sudah ada' \
	  '  make lab-stream [NAME=x] [PORT=8081] [DURATION=600] [ARGS="..."]' \
	  '                                       Seluruh misi + live view MJPEG di http://<server>:PORT/' \
	  '                                       (route_guidance=true; ARGS="--field right" untuk lapangan kanan)'

build:
	source /opt/ros/jazzy/setup.zsh && cd ros2_ws && colcon build --packages-select my_robot

test:
	source /opt/ros/jazzy/setup.zsh && cd ros2_ws/src/my_robot && PYTHONPATH=.:$$PYTHONPATH /usr/bin/python3 -m unittest discover -s test -p 'test_*.py' -v

headless:
	./scripts/run_asv_robot.zsh field:=$(FIELD) route_guidance:=$(ROUTE)

gazebo-gui:
	./scripts/run_asv_robot.zsh gui:=true field:=$(FIELD) route_guidance:=$(ROUTE)

rviz:
	./scripts/run_asv_robot.zsh gui:=true rviz:=true field:=$(FIELD) route_guidance:=$(ROUTE) view:=$(VIEW)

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
	sim_lab/lab.sh run $(or $(NAME),live) --stream $(or $(PORT),8081) --duration $(or $(DURATION),600) --params route_guidance=true $(ARGS)
