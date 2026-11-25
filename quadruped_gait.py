import pybullet as p
import pybullet_data
import time
import math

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
chassis_v = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=[body_half_length, body_half_width, body_height],
    rgbaColor=[0.2, 0.2, 0.2, 1],
)
chassis_c = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=[body_half_length, body_half_width, body_height],
)

hip_v = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=[0.7, 0.7, 0.7, 1])
hip_c = p.createCollisionShape(p.GEOM_SPHERE, radius=0.025)

femur_v = p.createVisualShape(
    p.GEOM_CYLINDER,
    radius=0.02,
    length=femur_base_length,
    visualFramePosition=[0, 0, -femur_base_length / 2],
    rgbaColor=[0.8, 0.2, 0.2, 1],
)
femur_c = p.createCollisionShape(
    p.GEOM_CYLINDER,
    radius=0.02,
    height=femur_base_length,
    collisionFramePosition=[0, 0, -femur_base_length / 2],
)

tibia_v = p.createVisualShape(
    p.GEOM_CYLINDER,
    radius=0.015,
    length=tibia_base_length,
    visualFramePosition=[0, 0, -tibia_base_length / 2],
    rgbaColor=[0.2, 0.8, 0.2, 1],
)
tibia_c = p.createCollisionShape(
    p.GEOM_CYLINDER,
    radius=0.015,
    height=tibia_base_length,
    collisionFramePosition=[0, 0, -tibia_base_length / 2],
)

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

foot_link_indices = []
current_link_idx = 0

for i in range(4):
    # 1. HIP ROLL
    link_masses.append(0.5)
    link_collision_indices.append(hip_c)
    link_visual_indices.append(hip_v)
    link_positions.append([leg_x_offsets[i], leg_y_offsets[i], -body_height])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(0)
    link_joint_types.append(p.JOINT_REVOLUTE)
    link_joint_axis_array.append([1, 0, 0])
    roll_idx = current_link_idx
    current_link_idx += 1

    # 2. HIP PITCH
    link_masses.append(0.5)
    link_collision_indices.append(hip_c)
    link_visual_indices.append(hip_v)
    link_positions.append([0, 0, 0])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(roll_idx + 1)
    link_joint_types.append(p.JOINT_REVOLUTE)
    link_joint_axis_array.append([0, 1, 0])
    pitch_idx = current_link_idx
    current_link_idx += 1

    # 3. FEMUR SLIDER
    link_masses.append(1.0)
    link_collision_indices.append(femur_c)
    link_visual_indices.append(femur_v)
    link_positions.append([0, 0, 0])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(pitch_idx + 1)
    link_joint_types.append(p.JOINT_PRISMATIC)
    link_joint_axis_array.append([0, 0, -1])
    femur_ext_idx = current_link_idx
    current_link_idx += 1

    # 4. KNEE PITCH
    link_masses.append(0.5)
    link_collision_indices.append(hip_c)
    link_visual_indices.append(hip_v)
    link_positions.append([0, 0, -femur_base_length])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(femur_ext_idx + 1)
    link_joint_types.append(p.JOINT_REVOLUTE)
    link_joint_axis_array.append([0, 1, 0])
    knee_idx = current_link_idx
    current_link_idx += 1

    # 5. TIBIA SLIDER
    link_masses.append(0.5)
    link_collision_indices.append(tibia_c)
    link_visual_indices.append(tibia_v)
    link_positions.append([0, 0, 0])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(knee_idx + 1)
    link_joint_types.append(p.JOINT_PRISMATIC)
    link_joint_axis_array.append([0, 0, -1])
    tibia_ext_idx = current_link_idx
    current_link_idx += 1

    # 6. FOOT TIP (Fixed link)
    link_masses.append(0.2)
    link_collision_indices.append(foot_c)
    link_visual_indices.append(foot_v)
    link_positions.append([0, 0, -tibia_base_length])
    link_orientations.append([0, 0, 0, 1])
    link_parent_indices.append(tibia_ext_idx + 1)
    link_joint_types.append(p.JOINT_FIXED)
    link_joint_axis_array.append([0, 0, 0])
    foot_link_indices.append(current_link_idx)
    current_link_idx += 1

link_inertial_positions = [[0, 0, 0] for _ in range(len(link_masses))]
link_inertial_orientations = [[0, 0, 0, 1] for _ in range(len(link_masses))]

# 4. Instantiate Multibody Assemblage
robotId = p.createMultiBody(
    baseMass=15.0,
    baseCollisionShapeIndex=chassis_c,
    baseVisualShapeIndex=chassis_v,
    basePosition=[0, 0, 0.45],
    linkMasses=link_masses,
    linkCollisionShapeIndices=link_collision_indices,
    linkVisualShapeIndices=link_visual_indices,
    linkOrientations=link_orientations,
    linkInertialFramePositions=link_inertial_positions,
    linkInertialFrameOrientations=link_inertial_orientations,
    linkParentIndices=link_parent_indices,
    linkJointTypes=link_joint_types,
    linkJointAxis=link_joint_axis_array,
    linkPositions=link_positions,
)

# Collect movable joint indices (calculateInverseKinematics omits fixed joints)
movable_joint_indices = []
for j in range(p.getNumJoints(robotId)):
    joint_info = p.getJointInfo(robotId, j)
    joint_type = joint_info[2]
    if joint_type != p.JOINT_FIXED:
        movable_joint_indices.append(j)
        if joint_type == p.JOINT_PRISMATIC:
            lower, upper = joint_info[8], joint_info[9]
            if lower < upper:
                p.changeDynamics(robotId, j, jointLowerLimit=lower, jointUpperLimit=upper)

def compute_local_foot_target(leg_idx, t, freq=2.0, stride=0.06, lift=0.02, stance_z=-0.36):
    # Diagonal trot offsets: legs 0 & 3 together, legs 1 & 2 together
    gait_offsets = [0.0, math.pi, math.pi, 0.0]
    theta = 2.0 * math.pi * freq * t + gait_offsets[leg_idx]

    x_local = leg_x_offsets[leg_idx] + math.cos(theta) * (stride * 0.5)
    y_local = leg_y_offsets[leg_idx]
    z_local = stance_z + max(0.0, math.sin(theta)) * lift
    return [x_local, y_local, z_local]

# 5. Simulation Loop
sim_time = 0.0
dt = 1.0 / 240.0

try:
    while True:
        sim_time += dt
        base_pos, base_orn = p.getBasePositionAndOrientation(robotId)

        # Solve IK per leg by transforming local foot target into world space
        commanded_targets = {}
        for leg_idx in range(4):
            local_target = compute_local_foot_target(leg_idx, sim_time)
            world_target, _ = p.multiplyTransforms(base_pos, base_orn, local_target, [0, 0, 0, 1])

            ik_solution = p.calculateInverseKinematics(
                bodyUniqueId=robotId,
                endEffectorLinkIndex=foot_link_indices[leg_idx],
                targetPosition=world_target,
            )

            # Update joints belonging to this leg (5 movable joints per leg)
            start = leg_idx * 5
            end = start + 5
            for idx in range(start, end):
                if idx < len(movable_joint_indices) and idx < len(ik_solution):
                    commanded_targets[movable_joint_indices[idx]] = ik_solution[idx]

        for j_idx, target_val in commanded_targets.items():
            p.setJointMotorControl2(
                bodyUniqueId=robotId,
                jointIndex=j_idx,
                controlMode=p.POSITION_CONTROL,
                targetPosition=target_val,
                force=600,
            )

        p.stepSimulation()
        time.sleep(dt)
except KeyboardInterrupt:
    p.disconnect()