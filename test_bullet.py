import pybullet as p
import pybullet_data
import time

# 1. Connect to visual graphics engine
physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

# 2. Add ground plane
planeId = p.loadURDF("plane.urdf")

# 3. Structural Dimensions (Meters)
body_half_length = 0.35
body_half_width = 0.20
body_height = 0.05

femur_base_length = 0.185  
max_femur_extension = 0.205 - 0.185  

tibia_base_length = 0.255  
max_tibia_extension = 0.331 - 0.255  

# Geometries and visual wrappers
chassis_v = p.createVisualShape(p.GEOM_BOX, halfExtents=[body_half_length, body_half_width, body_height], rgbaColor=[0.2, 0.2, 0.2, 1])
chassis_c = p.createCollisionShape(p.GEOM_BOX, halfExtents=[body_half_length, body_half_width, body_height])

# Small virtual connector for the dual-axis hip roll/pitch pivot intersection
hip_v = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=[0.7, 0.7, 0.7, 1])
hip_c = p.createCollisionShape(p.GEOM_SPHERE, radius=0.025)

femur_v = p.createVisualShape(p.GEOM_CYLINDER, radius=0.02, length=femur_base_length, visualFramePosition=[0, 0, -femur_base_length/2], rgbaColor=[0.8, 0.2, 0.2, 1])
femur_c = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.02, height=femur_base_length, collisionFramePosition=[0, 0, -femur_base_length/2])

tibia_v = p.createVisualShape(p.GEOM_CYLINDER, radius=0.015, length=tibia_base_length, visualFramePosition=[0, 0, -tibia_base_length/2], rgbaColor=[0.2, 0.8, 0.2, 1])
tibia_c = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.015, height=tibia_base_length, collisionFramePosition=[0, 0, -tibia_base_length/2])

foot_v = p.createVisualShape(p.GEOM_SPHERE, radius=0.02, rgbaColor=[0, 0, 0, 1])
foot_c = p.createCollisionShape(p.GEOM_SPHERE, radius=0.02)

# Spec arrays
link_masses = []
link_collision_indices = []
link_visual_indices = []
link_positions = []
link_orientations = []
link_parent_indices = []
link_joint_types = []
link_joint_axis_array = []

leg_x_offsets = [body_half_length, body_half_length, -body_half_length, -body_half_length]
leg_y_offsets = [body_half_width, -body_half_width, body_half_width, -body_half_width]

joint_index_map = {}
current_link_idx = 0

for i in range(4):
    # --- 1. HIP ROLL (Servo 1: Base to Hip Pivot) ---
    link_masses.append(0.5)
    link_collision_indices.append(hip_c)
    link_visual_indices.append(hip_v)
    link_positions.append([leg_x_offsets[i], leg_y_offsets[i], -body_height])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(0)  # Parent: Chassis Base
    link_joint_types.append(p.JOINT_REVOLUTE)
    link_joint_axis_array.append([1, 0, 0])  # Roll Axis (X)
    joint_index_map[f"leg_{i}_hip_roll"] = current_link_idx
    roll_idx = current_link_idx
    current_link_idx += 1
    
    # --- 2. HIP PITCH (Servo 2: Hip Pivot to Femur Base) ---
    link_masses.append(0.5)
    link_collision_indices.append(hip_c)
    link_visual_indices.append(hip_v)
    link_positions.append([0, 0, 0])  # Intersecting joint center
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(roll_idx + 1)  # Parent: Hip Roll Link
    link_joint_types.append(p.JOINT_REVOLUTE)
    link_joint_axis_array.append([0, 1, 0])  # Pitch Axis (Y)
    joint_index_map[f"leg_{i}_hip_pitch"] = current_link_idx
    pitch_idx = current_link_idx
    current_link_idx += 1

    # --- 3. FEMUR SLIDER (Linear Extension) ---
    link_masses.append(1.0)
    link_collision_indices.append(femur_c)
    link_visual_indices.append(femur_v)
    link_positions.append([0, 0, 0])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(pitch_idx + 1)  # Parent: Hip Pitch Link
    link_joint_types.append(p.JOINT_PRISMATIC)
    link_joint_axis_array.append([0, 0, -1])  # Telescopes down Z
    joint_index_map[f"leg_{i}_femur_ext"] = current_link_idx
    femur_ext_idx = current_link_idx
    current_link_idx += 1

    # --- 4. KNEE PITCH (Servo 3: Femur Lower to Tibia Base) ---
    link_masses.append(0.5)
    link_collision_indices.append(hip_c)
    link_visual_indices.append(hip_v)
    link_positions.append([0, 0, -femur_base_length])  # Positioned at base of femur cylinder
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(femur_ext_idx + 1)  # Parent: Femur Extended Element
    link_joint_types.append(p.JOINT_REVOLUTE)
    link_joint_axis_array.append([0, 1, 0])  # Pitch Axis (Y)
    joint_index_map[f"leg_{i}_knee_pitch"] = current_link_idx
    knee_idx = current_link_idx
    current_link_idx += 1

    # --- 5. TIBIA SLIDER (Linear Extension to Foot) ---
    link_masses.append(0.5)
    link_collision_indices.append(tibia_c)
    link_visual_indices.append(tibia_v)
    link_positions.append([0, 0, 0])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(knee_idx + 1)  # Parent: Knee Pitch Link
    link_joint_types.append(p.JOINT_PRISMATIC)
    link_joint_axis_array.append([0, 0, -1])  # Telescopes down Z
    joint_index_map[f"leg_{i}_tibia_ext"] = current_link_idx
    tibia_ext_idx = current_link_idx
    current_link_idx += 1
    
    # --- FOOT TIP ---
    link_masses.append(0.2)
    link_collision_indices.append(foot_c)
    link_visual_indices.append(foot_v)
    link_positions.append([0, 0, -tibia_base_length])  # Endpoint footprint location
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(tibia_ext_idx + 1)  # Parent: Tibia Extended Element
    link_joint_types.append(p.JOINT_FIXED)
    link_joint_axis_array.append([0, 0, 0])
    current_link_idx += 1

link_inertial_positions = [[0, 0, 0] for _ in range(len(link_masses))]
link_inertial_orientations = [[0, 0, 0, 1] for _ in range(len(link_masses))]

# Instantiate Multibody Assemblage
robotId = p.createMultiBody(
    baseMass=15.0,
    baseCollisionShapeIndex=chassis_c,
    baseVisualShapeIndex=chassis_v,
    basePosition=[0, 0, 0.7],  # Position high enough for full leg drop space
    linkMasses=link_masses,
    linkCollisionShapeIndices=link_collision_indices,
    linkVisualShapeIndices=link_visual_indices,
    linkOrientations=link_orientations,
    linkInertialFramePositions=link_inertial_positions,
    linkInertialFrameOrientations=link_inertial_orientations,
    linkParentIndices=link_parent_indices,
    linkJointTypes=link_joint_types,
    linkJointAxis=link_joint_axis_array,
    linkPositions=link_positions
)

# 4. Generate GUI Panel Controls and Safety Dynamic Bounds
slider_ids = {}
for name, j_idx in joint_index_map.items():
    if "roll" in name:
        slider_ids[name] = p.addUserDebugParameter(name, -0.6, 0.6, 0.0) # ~35 deg roll range
    elif "pitch" in name:
        slider_ids[name] = p.addUserDebugParameter(name, -1.2, 1.2, 0.0) # ~70 deg swing range
    elif "femur_ext" in name:
        slider_ids[name] = p.addUserDebugParameter(name, 0.0, max_femur_extension, 0.0)
        p.changeDynamics(robotId, j_idx, jointLowerLimit=0.0, jointUpperLimit=max_femur_extension)
    elif "tibia_ext" in name:
        slider_ids[name] = p.addUserDebugParameter(name, 0.0, max_tibia_extension, 0.0)
        p.changeDynamics(robotId, j_idx, jointLowerLimit=0.0, jointUpperLimit=max_tibia_extension)

print("\n🤖 3-DoF Rotational + Dual-Telescopic Quadruped Loaded Successfully!")
time.sleep(0.5)

# 5. Simulation Loop
try:
    while True:
        for name, j_idx in joint_index_map.items():
            try:
                target_pos = p.readUserDebugParameter(slider_ids[name])
                p.setJointMotorControl2(
                    bodyUniqueId=robotId,
                    jointIndex=j_idx,
                    controlMode=p.POSITION_CONTROL,
                    targetPosition=target_pos,
                    force=800
                )
            except p.error:
                continue
                
        p.stepSimulation()
        time.sleep(1./240.)
except KeyboardInterrupt:
    p.disconnect()
