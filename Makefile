# One-command ergonomics for ros2_teleop_playground
# Works both on the host (via Docker Compose) and directly inside the container.

COMPOSE_FILES := -f docker-compose.yml
LAUNCH_GUI := false

ifeq ($(GUI),1)
	COMPOSE_FILES += -f docker/docker-compose.x11.yml
	LAUNCH_GUI := true
endif

ifeq ($(WSLG),1)
	COMPOSE_FILES += -f docker/docker-compose.wslg.yml
	LAUNCH_GUI := true
endif

ifeq ($(HEADLESS),1)
	LAUNCH_GUI := false
endif

COMPOSE := docker compose $(COMPOSE_FILES)
IN_CONTAINER := $(wildcard /.dockerenv)
RT_TELEOP_DIR ?= ../rt-teleop

ifeq ($(IN_CONTAINER),)
define RUN_IN_WS
	$(COMPOSE) run --rm ros2 bash -c "$(1)"
endef
else
define RUN_IN_WS
	bash -c "source /opt/ros/jazzy/setup.bash && ([ ! -f /ros2_ws/install/setup.bash ] || source /ros2_ws/install/setup.bash) && $(1)"
endef
endif

.DEFAULT_GOAL := help
.PHONY: help build-img shell build test clean lab1 lab2 lab3 lab4 lab5 lab6 sim external-sdk tutorial tutorial-cli

help:
	@echo "ros2_teleop_playground targets:"
	@echo "  make build-img        Build the ROS 2 Jazzy Docker image"
	@echo "  make shell            Open an interactive bash shell in the container"
	@echo "  make build            Build workspace with colcon (--symlink-install)"
	@echo "  make test             Run colcon test and print verbose results"
	@echo "  make clean            Remove build/, install/, and log/"
	@echo "  make lab1 .. lab6     Launch Lab 1 through Lab 6"
	@echo "  make sim              Launch 3D Gazebo Harmonic physics + wrist camera simulation"
	@echo "  make external-sdk     Launch standalone ros2_control + UDP external SDK bridge"
	@echo "  make tutorial         Launch unified Web Learning Studio (requires ../rt-teleop)"
	@echo "  make tutorial-cli     Launch live 8-mission CLI tutorial across both repos"
	@echo ""
	@echo "GUI flags (default is headless):"
	@echo "  GUI=1                 Enable Ubuntu Linux X11 forwarding (run 'xhost +local:docker' first)"
	@echo "  WSLG=1                Enable Windows 11 WSL2 WSLg forwarding"
	@echo "  HEADLESS=1            Force headless mode"

build-img:
	$(COMPOSE) build

shell:
	$(COMPOSE) run --rm ros2 bash

build:
	$(call RUN_IN_WS,colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --no-warn-unused-cli)

test:
	$(call RUN_IN_WS,colcon test --event-handlers console_direct+ && colcon test-result --verbose)

clean:
	rm -rf build install log

lab1:
	$(call RUN_IN_WS,ros2 launch teleop_bringup lab1_qos.launch.py)

lab2:
	$(call RUN_IN_WS,ros2 launch teleop_bringup lab2_params_srv_action.launch.py)

lab3:
	$(call RUN_IN_WS,ros2 launch teleop_bringup lab3_lifecycle_safety.launch.py)

lab4:
	$(call RUN_IN_WS,ros2 launch teleop_bringup lab4_kinematics_tf2.launch.py gui:=$(LAUNCH_GUI))

lab5:
	$(call RUN_IN_WS,ros2 launch teleop_bringup lab5_ros2_control_rt.launch.py gui:=$(LAUNCH_GUI))

lab6:
	$(call RUN_IN_WS,ros2 launch teleop_bringup lab6_full_stack.launch.py gui:=$(LAUNCH_GUI))

sim:
	$(call RUN_IN_WS,ros2 launch teleop_bringup sim_gazebo.launch.py gui:=$(LAUNCH_GUI) rviz:=$(LAUNCH_GUI))

external-sdk:
	$(call RUN_IN_WS,ros2 launch teleop_bringup external_sdk.launch.py gui:=$(LAUNCH_GUI))

tutorial:
	@if [ ! -f "$(RT_TELEOP_DIR)/tutorial/start_tutorial.sh" ]; then \
		echo "Missing $(RT_TELEOP_DIR)/tutorial/start_tutorial.sh (override with RT_TELEOP_DIR=<path>)."; \
		exit 1; \
	fi
	bash "$(RT_TELEOP_DIR)/tutorial/start_tutorial.sh"

tutorial-cli:
	@if [ ! -f "$(RT_TELEOP_DIR)/demo/run_demo.sh" ]; then \
		echo "Missing $(RT_TELEOP_DIR)/demo/run_demo.sh (override with RT_TELEOP_DIR=<path>)."; \
		exit 1; \
	fi
	bash "$(RT_TELEOP_DIR)/demo/run_demo.sh" --playground-dir "$(CURDIR)" --tutorial $(if $(filter 1,$(GUI)),--gui,$(if $(filter 1,$(WSLG)),--wslg,))
