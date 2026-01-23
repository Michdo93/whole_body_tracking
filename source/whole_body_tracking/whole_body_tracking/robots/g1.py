import os
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from whole_body_tracking.assets import ASSET_DIR

# Configuration: G1 DoF version (23 or 29)
# Can be controlled via environment variable G1_DOF (default: 23)
G1_DOF = int(os.environ.get("G1_DOF", "23"))
if G1_DOF not in [23, 29]:
    raise ValueError(f"G1_DOF must be 23 or 29, got {G1_DOF}")

ARMATURE_5020 = 0.003609725
ARMATURE_7520_14 = 0.010177520
ARMATURE_7520_22 = 0.025101925
ARMATURE_4010 = 0.00425

NATURAL_FREQ = 10 * 2.0 * 3.1415926535  # 10Hz
DAMPING_RATIO = 2.0

STIFFNESS_5020 = ARMATURE_5020 * NATURAL_FREQ**2
STIFFNESS_7520_14 = ARMATURE_7520_14 * NATURAL_FREQ**2
STIFFNESS_7520_22 = ARMATURE_7520_22 * NATURAL_FREQ**2
STIFFNESS_4010 = ARMATURE_4010 * NATURAL_FREQ**2

DAMPING_5020 = 2.0 * DAMPING_RATIO * ARMATURE_5020 * NATURAL_FREQ
DAMPING_7520_14 = 2.0 * DAMPING_RATIO * ARMATURE_7520_14 * NATURAL_FREQ
DAMPING_7520_22 = 2.0 * DAMPING_RATIO * ARMATURE_7520_22 * NATURAL_FREQ
DAMPING_4010 = 2.0 * DAMPING_RATIO * ARMATURE_4010 * NATURAL_FREQ


def _get_g1_urdf_path(dof: int = G1_DOF) -> str:
    """Get the URDF path for the specified G1 DoF version."""
    if dof == 23:
        return f"{ASSET_DIR}/unitree_description/urdf/g1_23dof/g1_23dof.urdf"
    elif dof == 29:
        return f"{ASSET_DIR}/unitree_description/urdf/g1/main.urdf"
    else:
        raise ValueError(f"Unsupported DoF version: {dof}")


def _get_g1_actuators(dof: int = G1_DOF) -> dict:
    """Get actuator configuration for the specified G1 DoF version."""
    actuators = {
        "legs": ImplicitActuatorCfg(
            joint_names_expr=[
                ".*_hip_yaw_joint",
                ".*_hip_roll_joint",
                ".*_hip_pitch_joint",
                ".*_knee_joint",
            ],
            effort_limit_sim={
                ".*_hip_yaw_joint": 88.0,
                ".*_hip_roll_joint": 139.0,
                ".*_hip_pitch_joint": 88.0,
                ".*_knee_joint": 139.0,
            },
            velocity_limit_sim={
                ".*_hip_yaw_joint": 32.0,
                ".*_hip_roll_joint": 20.0,
                ".*_hip_pitch_joint": 32.0,
                ".*_knee_joint": 20.0,
            },
            stiffness={
                ".*_hip_pitch_joint": STIFFNESS_7520_14,
                ".*_hip_roll_joint": STIFFNESS_7520_22,
                ".*_hip_yaw_joint": STIFFNESS_7520_14,
                ".*_knee_joint": STIFFNESS_7520_22,
            },
            damping={
                ".*_hip_pitch_joint": DAMPING_7520_14,
                ".*_hip_roll_joint": DAMPING_7520_22,
                ".*_hip_yaw_joint": DAMPING_7520_14,
                ".*_knee_joint": DAMPING_7520_22,
            },
            armature={
                ".*_hip_pitch_joint": ARMATURE_7520_14,
                ".*_hip_roll_joint": ARMATURE_7520_22,
                ".*_hip_yaw_joint": ARMATURE_7520_14,
                ".*_knee_joint": ARMATURE_7520_22,
            },
        ),
        "feet": ImplicitActuatorCfg(
            effort_limit_sim=50.0,
            velocity_limit_sim=37.0,
            joint_names_expr=[".*_ankle_pitch_joint", ".*_ankle_roll_joint"],
            stiffness=2.0 * STIFFNESS_5020,
            damping=2.0 * DAMPING_5020,
            armature=2.0 * ARMATURE_5020,
        ),
        "waist_yaw": ImplicitActuatorCfg(
            effort_limit_sim=88,
            velocity_limit_sim=32.0,
            joint_names_expr=["waist_yaw_joint"],
            stiffness=STIFFNESS_7520_14,
            damping=DAMPING_7520_14,
            armature=ARMATURE_7520_14,
        ),
    }
    
    # Add waist roll/pitch joints for 29 DoF
    if dof == 29:
        actuators["waist"] = ImplicitActuatorCfg(
            effort_limit_sim=50,
            velocity_limit_sim=37.0,
            joint_names_expr=["waist_roll_joint", "waist_pitch_joint"],
            stiffness=2.0 * STIFFNESS_5020,
            damping=2.0 * DAMPING_5020,
            armature=2.0 * ARMATURE_5020,
        )
    
    # Configure arm actuators based on DoF
    arm_joint_names = [
        ".*_shoulder_pitch_joint",
        ".*_shoulder_roll_joint",
        ".*_shoulder_yaw_joint",
        ".*_elbow_joint",
        ".*_wrist_roll_joint",
    ]
    
    arm_effort_limits = {
        ".*_shoulder_pitch_joint": 25.0,
        ".*_shoulder_roll_joint": 25.0,
        ".*_shoulder_yaw_joint": 25.0,
        ".*_elbow_joint": 25.0,
        ".*_wrist_roll_joint": 25.0,
    }
    
    arm_velocity_limits = {
        ".*_shoulder_pitch_joint": 37.0,
        ".*_shoulder_roll_joint": 37.0,
        ".*_shoulder_yaw_joint": 37.0,
        ".*_elbow_joint": 37.0,
        ".*_wrist_roll_joint": 37.0,
    }
    
    arm_stiffness = {
        ".*_shoulder_pitch_joint": STIFFNESS_5020,
        ".*_shoulder_roll_joint": STIFFNESS_5020,
        ".*_shoulder_yaw_joint": STIFFNESS_5020,
        ".*_elbow_joint": STIFFNESS_5020,
        ".*_wrist_roll_joint": STIFFNESS_5020,
    }
    
    arm_damping = {
        ".*_shoulder_pitch_joint": DAMPING_5020,
        ".*_shoulder_roll_joint": DAMPING_5020,
        ".*_shoulder_yaw_joint": DAMPING_5020,
        ".*_elbow_joint": DAMPING_5020,
        ".*_wrist_roll_joint": DAMPING_5020,
    }
    
    arm_armature = {
        ".*_shoulder_pitch_joint": ARMATURE_5020,
        ".*_shoulder_roll_joint": ARMATURE_5020,
        ".*_shoulder_yaw_joint": ARMATURE_5020,
        ".*_elbow_joint": ARMATURE_5020,
        ".*_wrist_roll_joint": ARMATURE_5020,
    }
    
    # Add wrist pitch/yaw joints for 29 DoF
    if dof == 29:
        arm_joint_names.extend([".*_wrist_pitch_joint", ".*_wrist_yaw_joint"])
        arm_effort_limits.update({
            ".*_wrist_pitch_joint": 5.0,
            ".*_wrist_yaw_joint": 5.0,
        })
        arm_velocity_limits.update({
            ".*_wrist_pitch_joint": 22.0,
            ".*_wrist_yaw_joint": 22.0,
        })
        arm_stiffness.update({
            ".*_wrist_pitch_joint": STIFFNESS_4010,
            ".*_wrist_yaw_joint": STIFFNESS_4010,
        })
        arm_damping.update({
            ".*_wrist_pitch_joint": DAMPING_4010,
            ".*_wrist_yaw_joint": DAMPING_4010,
        })
        arm_armature.update({
            ".*_wrist_pitch_joint": ARMATURE_4010,
            ".*_wrist_yaw_joint": ARMATURE_4010,
        })
    
    actuators["arms"] = ImplicitActuatorCfg(
        joint_names_expr=arm_joint_names,
        effort_limit_sim=arm_effort_limits,
        velocity_limit_sim=arm_velocity_limits,
        stiffness=arm_stiffness,
        damping=arm_damping,
        armature=arm_armature,
    )
    
    return actuators


def get_g1_joint_names(dof: int = G1_DOF) -> list[str]:
    """Get the list of joint names for the specified G1 DoF version."""
    base_joints = [
        "left_hip_pitch_joint",
        "left_hip_roll_joint",
        "left_hip_yaw_joint",
        "left_knee_joint",
        "left_ankle_pitch_joint",
        "left_ankle_roll_joint",
        "right_hip_pitch_joint",
        "right_hip_roll_joint",
        "right_hip_yaw_joint",
        "right_knee_joint",
        "right_ankle_pitch_joint",
        "right_ankle_roll_joint",
        "waist_yaw_joint",
    ]
    
    if dof == 29:
        base_joints.extend(["waist_roll_joint", "waist_pitch_joint"])
    
    base_joints.extend([
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",
        "left_elbow_joint",
        "left_wrist_roll_joint",
    ])
    
    if dof == 29:
        base_joints.extend(["left_wrist_pitch_joint", "left_wrist_yaw_joint"])
    
    base_joints.extend([
        "right_shoulder_pitch_joint",
        "right_shoulder_roll_joint",
        "right_shoulder_yaw_joint",
        "right_elbow_joint",
        "right_wrist_roll_joint",
    ])
    
    if dof == 29:
        base_joints.extend(["right_wrist_pitch_joint", "right_wrist_yaw_joint"])
    
    return base_joints


def get_g1_body_names(dof: int = G1_DOF) -> list[str]:
    """Get the list of body names for tracking for the specified G1 DoF version."""
    base_bodies = [
        "pelvis",
        "left_hip_roll_link",
        "left_knee_link",
        "left_ankle_roll_link",
        "right_hip_roll_link",
        "right_knee_link",
        "right_ankle_roll_link",
        "torso_link",
        "left_shoulder_roll_link",
        "left_elbow_link",
    ]
    
    if dof == 23:
        base_bodies.append("left_wrist_roll_rubber_hand")
    else:  # 29 DoF
        base_bodies.append("left_wrist_yaw_link")
    
    base_bodies.extend([
        "right_shoulder_roll_link",
        "right_elbow_link",
    ])
    
    if dof == 23:
        base_bodies.append("right_wrist_roll_rubber_hand")
    else:  # 29 DoF
        base_bodies.append("right_wrist_yaw_link")
    
    return base_bodies




G1_CYLINDER_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        fix_base=False,
        replace_cylinders_with_capsules=True,
        asset_path=_get_g1_urdf_path(G1_DOF),
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True, solver_position_iteration_count=8, solver_velocity_iteration_count=4
        ),
        joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
            gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0, damping=0)
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.76),
        joint_pos={
            ".*_hip_pitch_joint": -0.312,
            ".*_knee_joint": 0.669,
            ".*_ankle_pitch_joint": -0.363,
            ".*_elbow_joint": 0.6,
            "left_shoulder_roll_joint": 0.2,
            "left_shoulder_pitch_joint": 0.2,
            "right_shoulder_roll_joint": -0.2,
            "right_shoulder_pitch_joint": 0.2,
        },
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.9,
    actuators=_get_g1_actuators(G1_DOF),
)

G1_ACTION_SCALE = {}
for a in G1_CYLINDER_CFG.actuators.values():
    e = a.effort_limit_sim
    s = a.stiffness
    names = a.joint_names_expr
    if not isinstance(e, dict):
        e = {n: e for n in names}
    if not isinstance(s, dict):
        s = {n: s for n in names}
    for n in names:
        if n in e and n in s and s[n]:
            G1_ACTION_SCALE[n] = 0.25 * e[n] / s[n]
