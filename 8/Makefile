SHELL := /bin/bash
PYTHON ?= python3
RUFF ?= ruff
ENV_FILE ?= .env
-include $(ENV_FILE)

ROBOTS ?=
export ROBOT_NAME ?=
MAP ?= maps/arena.yaml
CASE ?= config/endpoints.yaml
RESULTS ?= results
SCHEDULE ?= $(RESULTS)/schedule.json
MAX_EXPANSIONS ?= 10000

CONFIG_VARS := ROBOT_NAME ROS_DOMAIN_ID USE_SIM_TIME ROS_LOCALHOST_ONLY GUI CAMERA DEMO
DEFAULT_VARS := USE_SIM_TIME ROS_LOCALHOST_ONLY GUI CAMERA DEMO
$(foreach name,$(CONFIG_VARS),$(eval ENV_ORIGIN_$(name) := $(origin $(name))))
export ROS_DOMAIN_ID
export USE_SIM_TIME ?= true
export ROS_LOCALHOST_ONLY ?= 1
export GUI ?= false
export CAMERA ?= false
export DEMO ?= concurrent
export PYTHONDONTWRITEBYTECODE := 1

ROS_BASE := source /opt/ros/humble/setup.bash && \
  if [[ -f "$$HOME/turtlebot3_ws/install/local_setup.bash" ]]; then \
    source "$$HOME/turtlebot3_ws/install/local_setup.bash"; fi &&
ROS_OVERLAY := $(ROS_BASE) source ros2_ws/install/setup.bash &&
.DEFAULT_GOAL := help
.PHONY: require-domain help mast-head setup build sim localise nav rviz run require-sim \
  require-overlay baseline branches check plan test-a-star-time test-cbs \
  require-real require-real-selection require-real-single require-real-map \
  check-hardware mapping save-map pose teleop

COLOUR_RESET := \033[0m
COLOUR_CYAN := \033[36m
COLOUR_YELLOW := \033[33m
DISPLAY_GOALS := $(if $(MAKECMDGOALS),$(MAKECMDGOALS),help)
source_of = $(strip $(or \
  $(if $(filter command line,$(origin $(1))),command line),\
  $(if $(filter file,$(ENV_ORIGIN_$(1))),.env),\
  $(if $(findstring environment,$(ENV_ORIGIN_$(1))),shell),\
  $(if $(filter $(1),$(DEFAULT_VARS)),Makefile default,unset)))

mast-head:
	@printf '$(COLOUR_CYAN)==>$(COLOUR_RESET) Lab 8: Multi-agent path planning\n'
	@printf '$(COLOUR_CYAN)==>$(COLOUR_RESET) Command: $(COLOUR_YELLOW)%s$(COLOUR_RESET)\n' '$(DISPLAY_GOALS)'
	@printf '\nConfiguration: %s\n' '$(abspath $(ENV_FILE))'
	@if [[ ! -f "$(ENV_FILE)" ]]; then printf 'No local .env; copy .env.example before Task 1.\n'; fi
	@printf 'Simulation robots: %s\nMap: %s\n' '$(or $(ROBOTS),default demonstration)' '$(abspath $(MAP))'
	@printf '\n$(COLOUR_CYAN)ROS variables:$(COLOUR_RESET)\n'
	@args=( $(foreach name,$(CONFIG_VARS),"$(name):$(call source_of,$(name))") ); \
	for spec in "$${args[@]}"; do \
	  name=$${spec%%:*}; origin=$${spec#*:}; \
	  printf '  %s: $(COLOUR_YELLOW)%s$(COLOUR_RESET) (source: %s)\n' "$$name" "$${!name:-<unset>}" "$$origin"; \
	done
	@printf '\n'

##@ Main commands
help: mast-head ## Show available commands
	@printf '\nUsage: $(COLOUR_YELLOW)make <command> [VARIABLE=value]$(COLOUR_RESET)\n'
	@awk '\
	  function row(name, text) { printf "  %-17s %s\n", name, text } \
	  { sub(/\r$$/, "") } \
	  /^##@ / { printf "\n$(COLOUR_CYAN)%s$(COLOUR_RESET)\n", substr($$0, 5); next } \
	  /^ *[a-zA-Z0-9_.-]+[ \t]*:[^#]* ## / { \
	    match($$0, /[a-zA-Z0-9_.-]+/); name = substr($$0, RSTART, RLENGTH); \
	    match($$0, / ## /); row(name, substr($$0, RSTART + RLENGTH)) \
	  }' $(MAKEFILE_LIST)

setup: SUDO := $(if $(filter 0,$(shell id -u)),,sudo)
setup: ## Prepare package indexes for the Humble build
	@if ! compgen -G '/var/lib/apt/lists/*_Packages*' >/dev/null; then $(SUDO) apt-get update; fi
	@if [[ -z "$${ROSDEP_SOURCE_PATH:-}" ]] && ! compgen -G '/etc/ros/rosdep/sources.list.d/*.list' >/dev/null; then \
	  $(SUDO) rosdep init; \
	fi
	@rosdep update --rosdistro humble

build: mast-head ## Build the local planner and pinned video packages
	@$(ROS_BASE) mkdir -p ros2_ws/src && cd ros2_ws && \
	  vcs import src --input ../video.repos && \
	  rosdep install --from-paths ../packages src --ignore-src -y && \
	  { ros2 pkg prefix ffmpeg_image_transport >/dev/null 2>&1 || \
	    $(if $(filter 0,$(shell id -u)),,sudo) apt-get install -y ros-humble-ffmpeg-image-transport; } && \
	  colcon build --base-paths ../packages src --symlink-install \
	    --packages-up-to planner ros_video_encoder encoded_stream_rviz

##@ Robot setup and navigation (Task 1 uses SIM)
sim: ## Start Gazebo with the two demonstration robots
localise: ## Start one shared map and AMCL for selected SIM or REAL robots
nav: ## Start namespaced Nav2 for selected SIM or REAL robots
rviz: ## Show selected SIM or REAL robots
run: ## Run the demonstration (DEMO=concurrent or waiting)

SIM_ARGS = $(if $(ROBOTS),"robots_file:=$(abspath $(ROBOTS))")
ROBOT_ARGS = $(SIM_ARGS) $(if $(filter false,$(USE_SIM_TIME)),"robot_name:=$(ROBOT_NAME)")
sim: require-sim
ifeq ($(USE_SIM_TIME),false)
localise: require-real require-real-map check-hardware
nav: require-real check-hardware
rviz: require-real require-real-selection
else
localise nav rviz: require-sim
endif
sim rviz: mast-head require-overlay
	@$(ROS_OVERLAY) exec ros2 launch ./launch/navigation.launch.py \
	  "component:=$@" \
	  "map_file:=$(abspath $(MAP))" "gui:=$(GUI)" "camera:=$(CAMERA)" \
	  "use_sim_time:=$(USE_SIM_TIME)" $(ROBOT_ARGS)

localise: mast-head
	@$(ROS_BASE) exec ros2 launch ./launch/navigation.launch.py \
	  "component:=localise" "map_file:=$(abspath $(MAP))" \
	  "use_sim_time:=$(USE_SIM_TIME)" $(ROBOT_ARGS)

nav: mast-head require-overlay
	@$(ROS_OVERLAY) exec ros2 launch ./launch/navigation.launch.py \
	  "component:=nav" "use_sim_time:=$(USE_SIM_TIME)" $(ROBOT_ARGS)

run: mast-head require-sim
	@$(ROS_BASE) exec python3 scripts/dispatch.py --demo "$(DEMO)"

require-domain:
	@[[ "$$ROS_DOMAIN_ID" =~ ^(0|[1-9][0-9]{0,2})$$ ]] && \
	  (( 10#$$ROS_DOMAIN_ID <= 232 )) || { \
	  echo 'Set ROS_DOMAIN_ID to your assigned domain (0-232, no leading zeros).' >&2; exit 2; }

require-sim: require-domain
	@[[ "$$USE_SIM_TIME" == true && "$$ROS_LOCALHOST_ONLY" == 1 ]] || { \
	  echo 'SIM requires USE_SIM_TIME=true and ROS_LOCALHOST_ONLY=1.' >&2; \
	  exit 2; }
	@test -f /opt/ros/humble/setup.bash || { \
	  echo 'Live simulation needs the existing ROS 2 Humble installation.' >&2; \
	  exit 2; }

##@ Physical robot tools (staff-started Humble drivers)
require-real: require-domain
	@[[ "$$USE_SIM_TIME" == false && "$$ROS_LOCALHOST_ONLY" == 0 ]] || { \
	  echo 'REAL requires USE_SIM_TIME=false and ROS_LOCALHOST_ONLY=0.' >&2; exit 2; }
	@test -f /opt/ros/humble/setup.bash || { \
	  echo 'REAL needs the existing ROS 2 Humble installation.' >&2; exit 2; }

require-real-selection:
	@$(PYTHON) scripts/real_robots.py --robots-file "$(ROBOTS)" --robot-name "$$ROBOT_NAME" >/dev/null

require-real-single: require-real-selection
	@[[ -n "$$ROBOT_NAME" && -z "$(ROBOTS)" ]] || { \
	  echo 'Select one allocated robot with ROBOT_NAME; leave ROBOTS unset.' >&2; exit 2; }

require-real-map:
	@test -f "$(MAP)" && [[ "$$(realpath -e -- "$(MAP)")" != "$$(realpath -e -- maps/arena.yaml)" ]] || { \
	  echo 'Set MAP to the approved saved physical map YAML, not maps/arena.yaml.' >&2; exit 2; }

check-hardware: mast-head require-real require-real-selection ## Check scan, odometry, TF and Twist for selected physical robots
	@$(ROS_BASE) names="$$(python3 scripts/real_robots.py --robots-file "$(ROBOTS)" --robot-name "$$ROBOT_NAME")" && \
	  for name in $$names; do python3 scripts/check_hardware.py "$$name" || exit $$?; done

mapping: mast-head require-real-single check-hardware ## Map with one physical robot; stop AMCL and other map publishers first
	@$(ROS_BASE) exec ros2 launch ./launch/rtab.launch.py "robot_name:=$$ROBOT_NAME" "use_sim_time:=false"

save-map: mast-head require-real ## Save /map to a new relative MAP=...yaml file
	@$(ROS_BASE) exec bash scripts/save-map.sh "$(MAP)"

pose: mast-head require-real require-real-single ## Read one physical robot's map-frame pose
	@$(ROS_BASE) exec ros2 run tf2_ros tf2_echo map "$$ROBOT_NAME/base_footprint"

teleop: mast-head require-real-single check-hardware ## Drive one robot; stop Nav2 and obtain staff permission first
	@$(ROS_BASE) TURTLEBOT3_MODEL=burger exec ros2 run turtlebot3_teleop teleop_keyboard \
	  --ros-args -r "cmd_vel:=/$$ROBOT_NAME/cmd_vel"

require-overlay:
	@test -f ros2_ws/install/setup.bash || { \
	  echo 'Run make build in Lab 8 first.' >&2; \
	  exit 2; }

##@ Task 2: Develop your planner (offline)
PLAN_VIEW = $(PYTHON) scripts/plan_view.py --map "$(MAP)" --case "$(CASE)"

TEST_all := discover -s tests -t .
TEST_space_time := tests.test_space_time
TEST_detect := tests.test_conflicts.ConflictTests
TEST_split := tests.test_conflicts
TEST_conflicts := tests.test_conflicts
TEST_cbs := tests.test_cbs

test-a-star-time: ## Test your space-time A* on named maps (offline)
	@TASK2_PLANNER=exercises $(PYTHON) -m unittest -vf tests.test_space_time.SpaceTimeTests

test-cbs: ## Test conflicts, constraints, replanning and complete CBS (offline)
	@TASK2_PLANNER=exercises $(PYTHON) -m unittest -vf \
	  tests.test_conflicts.ConflictTests tests.test_conflicts.SplitTests \
	  tests.test_cbs.ReplanTests tests.test_cbs.CBSTests

baseline: ## Show the arena grid and plan each robot's route with unconstrained space-time A*
	@$(PLAN_VIEW) independent "$(RESULTS)/independent.html"

check: PART ?= all
check: ## Run tests (PART=all, space_time, detect, split, conflicts or cbs). Include footprint tests with TEST_CLEARANCE=1 make check
	$(if $(TEST_$(PART)),,$(error Unknown test selection PART=$(PART)))
	@TASK2_PLANNER=exercises $(PYTHON) -m unittest $(TEST_$(PART)) -f

branches: PART ?= conflicts
branches: ## View the first point-robot conflict and its alternatives (PART=detect, split or conflicts)
	@$(PLAN_VIEW) branches "$(RESULTS)/independent_branches.html" --part "$(PART)"

plan: ## Use your CBS to plan routes and check footprint clearance before saving the schedule
	@$(PLAN_VIEW) schedule "$(SCHEDULE)" --max-expansions "$(MAX_EXPANSIONS)"
