MODE ?= fixed
SIDE ?= right
SDK_DIR ?= /opt/sharpa-wave-sdk
BUILD_NETWORK ?= default
IMAGE := sharpa-mujoco:jazzy
CLANG_FORMAT ?= clang-format-18
CPP_FILES := $(shell find src -type f \( -name '*.cpp' -o -name '*.hpp' \))

.PHONY: build init format format-check lint help run run-headless fingers gestures test test-sdk shell

build: init
	docker build --network="$(BUILD_NETWORK)" -t "$(IMAGE)" .

init:
	GIT_LFS_SKIP_SMUDGE=1 git submodule update --init --depth 1 -- thirdparty/sharpa-urdf-usd-xml

format:
	$(CLANG_FORMAT) -i $(CPP_FILES)

format-check:
	$(CLANG_FORMAT) --dry-run --Werror $(CPP_FILES)

lint: init
	docker build --network="$(BUILD_NETWORK)" --target lint .

help:
	@printf '%s\n' \
		'make init          Fetch the W01 model' \
		'make build         Build the Docker image and run the C++ tests' \
		'make format        Format C++ files with clang-format-18' \
		'make format-check  Check C++ formatting' \
		'make lint          Run clang-tidy-18 in Docker' \
		'make run           Start the emulator with the MuJoCo viewer' \
		'make run-headless  Start the emulator without the viewer' \
		'make fingers       Flex each finger in turn' \
		'make gestures      Move the base and perform gestures (mobile mode)' \
		'make shell         Open a shell in the running container' \
		'make test          Build the image and test physics, ROS 2 and the viewer' \
		'make test-sdk      Check compatibility with the SDK in SDK_DIR' \
		'' \
		'The defaults are MODE=fixed and SIDE=right.' \
		'For the left hand on a mobile base, run these commands in separate terminals.' \
		'  make run MODE=mobile SIDE=left' \
		'  make gestures SIDE=left'

run:
	./docker/run.sh "$(MODE)" "$(SIDE)"

run-headless:
	./docker/run.sh "$(MODE)" "$(SIDE)" --no-viewer

fingers gestures:
	docker exec "w01-$(SIDE)" /entrypoint.sh ros2 run sharpa_mujoco \
		$(if $(filter fingers,$@),finger_demo,gesture_demo) --ros-args -p "side:=$(SIDE)"

shell:
	docker exec -it "w01-$(SIDE)" /entrypoint.sh bash

test: build
	docker run --rm --network none --user "$$(id -u):$$(id -g)" -e HOME=/tmp \
		$(IMAGE) /ws/test.sh

test-sdk: build
	docker run --rm --network none \
		--mount "type=bind,src=$(SDK_DIR),dst=/opt/sharpa-wave-sdk,readonly" \
		$(IMAGE) /ws/test-sdk.sh
