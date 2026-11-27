# ARCoS-Lab - Ouster OS1-128
# x86_64 workstation (Dell Precision 5860 Tower) / ROS 2 Humble

CONTAINER_NAME = ouster-os1-128
TAG = arcoslab-ouster:os1-128-x86

OUSTER_DIR = ros2_ws/src/ouster-ros
OUSTER_COMMIT = bbe9a890012226f7d9354250bbe212852b2443f2

# The container runs as the host user, so the files colcon writes into
# ros2_ws/ belong to you (same as tower/panda_sim).
HOST_USER = --user $(shell id -u):$(shell id -g) -e HOME=/tmp

.PHONY: help setup .pull .build .colcon_build run debug stop fix-owner

help:
	@echo "Available commands:"
	@echo "  make setup          .pull + .build + run + .colcon_build (first time)"
	@echo "  make .pull          Download the Ouster driver (pinned) and apply the patch"
	@echo "  make .build         Build the Docker image"
	@echo "  make run            Start the Docker container"
	@echo "  make debug          Open a terminal in the container"
	@echo "  make .colcon_build  Build the ROS 2 workspace"
	@echo "  make stop           Stop the Docker container"
	@echo "  make fix-owner      Once, if ros2_ws/ has root-owned files"

setup:
	$(MAKE) .pull
	$(MAKE) .build
	$(MAKE) run
	$(MAKE) .colcon_build

.pull:
	mkdir -p ros2_ws/src
	@if [ ! -d "$(OUSTER_DIR)/.git" ]; then \
	git clone -b ros2 --recurse-submodules \
	https://github.com/ouster-lidar/ouster-ros.git \
	$(OUSTER_DIR); \
	git -C $(OUSTER_DIR) checkout --detach $(OUSTER_COMMIT); \
	fi
	@test "$$(git -C $(OUSTER_DIR) rev-parse HEAD)" = "$(OUSTER_COMMIT)" || \
	{ echo "ERROR: Unexpected Ouster driver version"; exit 1; }
	git -C $(OUSTER_DIR) submodule update --init --recursive
	@if git -C $(OUSTER_DIR) apply --reverse --check "$(CURDIR)/patches/ouster-window-compat.patch" >/dev/null 2>&1; then echo "Ouster WINDOW patch already applied."; elif git -C $(OUSTER_DIR) apply --check "$(CURDIR)/patches/ouster-window-compat.patch" >/dev/null 2>&1; then git -C $(OUSTER_DIR) apply "$(CURDIR)/patches/ouster-window-compat.patch" && echo "Ouster WINDOW patch applied."; else echo "ERROR: Cannot apply Ouster WINDOW patch."; exit 1; fi

.build:
	docker build \
	--tag=$(TAG) \
	--network=host \
	.

run:
	@xhost +si:localuser:$(shell id -un) > /dev/null
	docker run \
	--detach \
	--rm \
	--init \
	--network=host \
	$(HOST_USER) \
	-e DISPLAY=$(DISPLAY) \
	-e QT_X11_NO_MITSHM=1 \
	-v /tmp/.X11-unix:/tmp/.X11-unix \
	-v $(CURDIR)/config:/ouster_config:ro \
	-v $(CURDIR)/ros2_ws:/ros2_ws:rw \
	--name $(CONTAINER_NAME) \
	$(TAG) bash -c "tail -f /dev/null"

debug:
	@docker exec -it $(CONTAINER_NAME) bash -c \
	"source /sbin/ros_entrypoint.sh && exec bash"

.colcon_build:
	@docker exec -it $(CONTAINER_NAME) bash -c \
	"source /ros2_ws/build_ws.sh"

# Once, for files created when the container still ran as root
fix-owner:
	docker run --rm -v $(CURDIR)/ros2_ws:/ros2_ws $(TAG) \
		chown -R $(shell id -u):$(shell id -g) /ros2_ws

stop:
	@docker stop -t 1 $(CONTAINER_NAME)
