## Configuration

ARTIFACTS := \
	.cache \
	build \
	install \
	log

## Recipes

# Build all packages in the workspace.
all:
	colcon build --symlink-install

# Launch all nodes.
launch: all
	ros2 launch zebra_description gazebo.launch.py

# Export compile commands for clangd language server.
export_compile_commands:
	colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
	jq -s 'add' build/*/compile_commands.json > compile_commands.json

# Remove build artifacts and caches.
clean:
	rm -rf $(ARTIFACTS)

.PHONY: all export_compile_commands launch clean
