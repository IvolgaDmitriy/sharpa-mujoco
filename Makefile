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
		'make init          Скачать модель W01' \
		'make build         Собрать Docker-образ и запустить тесты C++' \
		'make format        Отформатировать C++ через clang-format-18' \
		'make format-check  Проверить форматирование C++' \
		'make lint          Запустить clang-tidy-18 в Docker' \
		'make run           Запустить эмулятор с окном MuJoCo' \
		'make run-headless  Запустить без окна (--no-viewer)' \
		'make fingers       Поочерёдно согнуть пальцы' \
		'make gestures      Переместить базу и показать жесты (mobile)' \
		'make shell         Открыть терминал в работающем контейнере' \
		'make test          Собрать образ и проверить физику, ROS и viewer' \
		'make test-sdk      Проверить совместимость с SDK из SDK_DIR' \
		'' \
		'По умолчанию MODE=fixed SIDE=right. Для левой руки на подвижной базе:' \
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
