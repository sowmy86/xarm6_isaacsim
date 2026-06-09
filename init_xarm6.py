import os
import numpy as np
from isaacsim import SimulationApp

# Set ROS_PACKAGE_PATH for mesh resolution
os.environ["ROS_PACKAGE_PATH"] = "/home/soham/pfizer_arm/src/xarm_ros2"

# Start the simulation app
simulation_app = SimulationApp({"headless": False})

import sys
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation

# Workspace Directory
WORKSPACE_DIR = "/home/soham/Desktop/robot_workspace"

# Create world
world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

# Original URDF path
original_urdf = os.path.join(WORKSPACE_DIR, "xarm6_robot.urdf")
fixed_urdf = os.path.join(WORKSPACE_DIR, "xarm6_fixed.urdf")

if not os.path.exists(original_urdf):
    print(f"Original URDF not found at {original_urdf}")
    simulation_app.close()
    sys.exit()

# Fix URDF paths and meshes
with open(original_urdf, 'r') as f:
    content = f.read()

content = content.replace("/base.stl", "/link_base.stl")
content = content.replace("/base_vhacd.obj", "/link_base.stl")
content = content.replace("/collision/", "/visual/")
content = content.replace("_vhacd.obj", ".stl")

with open(fixed_urdf, 'w') as f:
    f.write(content)

# Import configuration
status, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
import_config.merge_fixed_joints = False
import_config.fix_base = True

print("Importing xArm 6 URDF...")
status, prim_path = omni.kit.commands.execute(
    "URDFParseAndImportFile",
    urdf_path=fixed_urdf,
    import_config=import_config,
    get_articulation_root=True,
)

if status:
    print(f"Successfully imported at {prim_path}")
    xarm6 = Articulation(prim_paths_expr=prim_path, name="xarm6")
    
    # Initialize the world
    world.reset()
    
    # Crucial: Articulation must be initialized after world reset for physics handles to be valid
    xarm6.initialize()
    
    print("Isaac Sim with xArm 6 opened.")
    print("Moving the arm with a simple sine wave motion...")
    
    frame = 0
    while simulation_app.is_running():
        # Calculate a simple sine wave motion for the joints
        pos = np.sin(frame * 0.05) * 0.5
        
        # Apply the position to specific joints
        joint_positions = np.zeros(xarm6.num_dof)
        if xarm6.num_dof >= 3:
            joint_positions[1] = pos  # Move the second joint
            joint_positions[2] = -pos # Move the third joint
            joint_positions[3] = pos # Move the forth joint
            joint_positions[4] = -pos # Move the fifth joint
            joint_positions[5] = pos # Move the forth joint
            joint_positions[0] = -pos # Move the fifth joint
        
        # set_joint_positions only works when simulation is playing
        xarm6.set_joint_positions(joint_positions)
        
        world.step(render=True)
        frame += 1
else:
    print("Failed to import URDF.")

simulation_app.close()
