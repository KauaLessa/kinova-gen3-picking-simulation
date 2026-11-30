"""Joint limits of the Kinova Gen3 (rad).

Joints 1, 3, 5 and 7 are continuous: they are kept in [-pi, pi).
Joints 2, 4 and 6 use the range of the MuJoCo model (2.24, 2.57, 2.09 rad), about 0.01 rad
inside the datasheet values (128.9, 147.8 and 120.3 deg = 2.250, 2.580 and 2.100 rad).
"""
import numpy as np

JOINT_LIMITS = np.array([
    [-np.pi, np.pi],  # joint_1 (continuous)
    [-2.24, 2.24],    # joint_2
    [-np.pi, np.pi],  # joint_3 (continuous)
    [-2.57, 2.57],    # joint_4
    [-np.pi, np.pi],  # joint_5 (continuous)
    [-2.09, 2.09],    # joint_6
    [-np.pi, np.pi],  # joint_7 (continuous)
])

# Maximum joint speeds (rad/s), datasheet table 40: large actuators (joints 1-4) 79.64 deg/s,
# small actuators (joints 5-7) 69.91 deg/s.
VELOCITY_LIMITS = np.array([1.39, 1.39, 1.39, 1.39, 1.22, 1.22, 1.22])

LIMITED = [1, 3, 5]         # indices of joints 2, 4 and 6
CONTINUOUS = [0, 2, 4, 6]   # indices of joints 1, 3, 5 and 7
