## Configuration

ARTIFACTS := \
	.cache \
	build \
	install \
	log

## Recipes

all: # Build all packages in the workspace.
	colcon build --symlink-install

clean: # Remove build artifacts and caches.
	rm -rf $(ARTIFACTS)

install: # Install all required dependencies.
	rosdep install --from-paths src --ignore-src -r -y
	npm install

export_compile_commands: # Export compile commands for clangd language server.
	colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
	jq -s 'add' build/*/compile_commands.json > compile_commands.json


## Convenience shortcuts

gazebo: all
	. install/setup.sh && ros2 launch zebra_description gazebo.launch.py

display:
	. install/setup.sh && ros2 launch zebra_description display.launch.py

sensors:
	. install/setup.sh && ros2 launch zebra_description sensors.launch.py

teleop:
	ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true -p stamped:=true


.PHONY: all clean export_compile_commands gazebo display teleop
