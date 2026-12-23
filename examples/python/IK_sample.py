from dataclasses import dataclass
import numpy as np
import json



L1 : float = 32.5 # mm
L2 : float = 90
L3 : float = 90
L4 : float = 25

desired_wrist_angle : float = np.deg2rad(-90)

# comp for wrist 16.46

@dataclass(frozen=True)
class Point3D:
    x: float
    y: float
    z: float

@dataclass(frozen=True)
class Point2D_prime:
    r: float
    z_prime: float

point = Point3D(60, 60, 30)
#vec = np.array([p.x, p.y, p.z])

def radians_to_degrees(radian : float) -> float:
    return np.degrees(radian)

def base_yaw_radians(p : Point3D)->float:
    return np.atan2(p.y,p.x)


def calculate_point_prime(p : Point3D) -> Point2D_prime:
    r : float = np.sqrt((p.x * p.x) + (p.y * p.y))
    z_prime : float = p.z - L1
    return Point2D_prime(r,z_prime)

def calculate_wrist_poistion(p_prime : Point2D_prime) -> Point2D_prime:
    r_w = p_prime.r - L4 * np.cos(desired_wrist_angle)
    z_w = p_prime.z_prime - L4 * np.sin(desired_wrist_angle)
    return Point2D_prime(r_w,z_w)


def calculate_elbow_angle_radians(point_prime_wrist : Point2D_prime) -> float:
    d_squared = np.square(point_prime_wrist.r) + np.square(point_prime_wrist.z_prime) # distance from the shoulder joint to the wrist joint
    x = d_squared - np.square(L2) - np.square(L3)
    y = 2 * L2 * L3
    cos_elbow = x/y

    if not -1.0 <= cos_elbow <= 1.0:
        raise ValueError("Target is outside the robot's reachable workspace")

    cos_elbow = np.clip(cos_elbow, -1.0, 1.0)


    return np.arccos(cos_elbow)

def calculate_shoulder_angle_radians(point_prime_wrist : Point2D_prime, elbow_angle_radians : float) -> float:
    alpha : float = np.atan2(point_prime_wrist.z_prime,point_prime_wrist.r)
    beta : float = np.atan2(L3 * np.sin(elbow_angle_radians), L2 + L3 * np.cos(elbow_angle_radians))
    return (alpha - beta)

def calculate_wrist_angle_radians(shoulder_angle : float, elbow_angle : float) -> float:
    return (desired_wrist_angle - shoulder_angle - elbow_angle)




def ik_to_servo_angles(
    base: float,
    shoulder: float,
    elbow: float,
    wrist: float
) -> dict:

    return {
        "BASE": base,
        "SHOULDER": shoulder + 90,
        "ELBOW": elbow,
        "WRIST": (90 + wrist) * -1,
        "HAND": 0
    }



point_prime : Point2D_prime = calculate_point_prime(point)
point_prime_wrist : Point2D_prime = calculate_wrist_poistion(point_prime)

base_angle_radians = base_yaw_radians(point)
elbow_angle_radians = calculate_elbow_angle_radians(point_prime_wrist)
shoulder_angle_radians = calculate_shoulder_angle_radians(point_prime_wrist,elbow_angle_radians)
wrist_angle_radians = calculate_wrist_angle_radians(shoulder_angle_radians,elbow_angle_radians)

base_angle_degrees = radians_to_degrees(base_angle_radians)
shoulder_angle_degrees = radians_to_degrees(shoulder_angle_radians)
elbow_angle_degrees = radians_to_degrees(elbow_angle_radians)
wrist_angle_degrees = radians_to_degrees(wrist_angle_radians)

print(f"Base angle: {base_angle_degrees}")
print(f"Shoulder angle: {shoulder_angle_degrees}")
print(f"Elbow angle: {elbow_angle_degrees}")
print(f"Wrist angle: {wrist_angle_degrees}")




joints_out : dict = ik_to_servo_angles(base_angle_degrees,shoulder_angle_degrees,elbow_angle_degrees,wrist_angle_degrees)

json_joints_out = json.dumps(joints_out)

print(json_joints_out)







