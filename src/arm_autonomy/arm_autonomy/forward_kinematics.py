import math
import numpy as np


# ==========================================
# ASSIGNMENT 2 - ROBOT DIMENSIONS
# All dimensions are in metres
# ==========================================

BASE_HEIGHT = 0.071

L1 = 0.100
L2 = 0.128
L3 = 0.070
LE = 0.110


# ==========================================
# TRANSLATION MATRIX
# ==========================================

def translation(x, y, z):

    return np.array([
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ], dtype=float)


# ==========================================
# ROTATION AROUND Z
# ==========================================

def rotation_z(theta):

    c = math.cos(theta)
    s = math.sin(theta)

    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1]
    ], dtype=float)


# ==========================================
# ROTATION AROUND Y
# ==========================================

def rotation_y(theta):

    c = math.cos(theta)
    s = math.sin(theta)

    return np.array([
        [ c, 0, s, 0],
        [ 0, 1, 0, 0],
        [-s, 0, c, 0],
        [ 0, 0, 0, 1]
    ], dtype=float)


# ==========================================
# FORWARD KINEMATICS - TRANSFORMATION MATRIX
# ==========================================

def forward_kinematics(joint_angles):

    q = np.asarray(joint_angles, dtype=float)

    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError(
            'Four finite joint angles are required.'
        )

    q1, q2, q3, q4 = q

    T01 = (
        translation(0, 0, BASE_HEIGHT)
        @ rotation_z(q1)
    )

    T12 = (
        translation(0, 0, L1)
        @ rotation_y(q2)
    )

    T23 = (
        translation(L2, 0, 0)
        @ rotation_y(q3)
    )

    T34 = (
        translation(L3, 0, 0)
        @ rotation_y(q4)
    )

    T4E = translation(LE, 0, 0)

    T0E = T01 @ T12 @ T23 @ T34 @ T4E

    return T0E


# ==========================================
# EXTRACT TCP POSITION
# ==========================================

def get_position(joint_angles):

    T = forward_kinematics(joint_angles)

    return T[:3, 3].copy()


# ==========================================
# GEOMETRIC FORWARD KINEMATICS
# Used to independently check the matrices
# ==========================================

def geometric_fk(joint_angles):

    q = np.asarray(joint_angles, dtype=float)

    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError(
            'Four finite joint angles are required.'
        )

    q1, q2, q3, q4 = q

    r = (
        L2 * math.cos(q2)
        + L3 * math.cos(q2 + q3)
        + LE * math.cos(q2 + q3 + q4)
    )

    x = r * math.cos(q1)

    y = r * math.sin(q1)

    z = (
        BASE_HEIGHT + L1
        - L2 * math.sin(q2)
        - L3 * math.sin(q2 + q3)
        - LE * math.sin(q2 + q3 + q4)
    )

    return np.array([x, y, z])


# ==========================================
# FORWARD KINEMATICS TESTS
# ==========================================

def main():

    np.set_printoptions(
        precision=6,
        suppress=True
    )

    test_cases = [
        ('Home position', [0, 0, 0, 0]),

        ('Base rotation', [90, 0, 0, 0]),

        ('Shoulder upwards', [0, -30, 0, 0]),

        ('Elbow rotation', [0, 0, 30, 0]),

        ('Wrist rotation', [0, 0, 0, 30]),

        ('Combined movement', [30, -30, 40, 10])
    ]

    print('\nFORWARD KINEMATICS TESTS')

    for name, angles_deg in test_cases:

        angles_rad = np.radians(angles_deg)

        T = forward_kinematics(angles_rad)

        matrix_position = T[:3, 3]

        geometric_position = geometric_fk(
            angles_rad
        )

        error = np.linalg.norm(
            matrix_position - geometric_position
        )

        print('\n' + '=' * 45)

        print('Test:', name)

        print('Joint angles (deg):', angles_deg)

        print('\nTransformation matrix:')

        print(T)

        print('\nTCP position (metres):')

        print(matrix_position)

        print('\nTCP position (millimetres):')

        print(matrix_position * 1000)

        print('\nGeometric FK:')

        print(geometric_position)

        print('Difference:', error)

        assert error < 1e-9, 'FK methods disagree'

        print('Test: PASSED')

    assert np.allclose(
        get_position([0, 0, 0, 0]),
        [0.308, 0.0, 0.171]
    )

    print('\nALL FK TESTS PASSED')


if __name__ == '__main__':

    main()

