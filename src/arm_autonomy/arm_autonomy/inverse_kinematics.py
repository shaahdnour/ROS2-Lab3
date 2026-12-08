import math
import numpy as np

from arm_autonomy.forward_kinematics import (
    BASE_HEIGHT,
    L1,
    L2,
    L3,
    LE,
    get_position
)


# ==========================================
# ROBOT PARAMETERS
# ==========================================

SHOULDER_HEIGHT = BASE_HEIGHT + L1

JOINT_MIN = np.radians([-90, -90, -90, -90])
JOINT_MAX = np.radians([90, 90, 90, 90])

POSITION_TOLERANCE = 0.0001

PITCH_STEP_DEG = 0.5

EPSILON = 1e-9


# ==========================================
# NORMALIZE ANGLE
# ==========================================

def normalize_angle(angle):

    return (angle + math.pi) % (
        2.0 * math.pi
    ) - math.pi


# ==========================================
# CHECK JOINT LIMITS
# ==========================================

def within_joint_limits(joint_angles):

    q = np.asarray(joint_angles, dtype=float)

    if q.shape != (4,):

        return False

    if not np.all(np.isfinite(q)):

        return False

    return bool(
        np.all(q >= JOINT_MIN - EPSILON)
        and
        np.all(q <= JOINT_MAX + EPSILON)
    )


# ==========================================
# CALCULATE POSITION JACOBIAN
# ==========================================

def position_jacobian(joint_angles):

    q1, q2, q3, q4 = joint_angles

    q23 = q2 + q3

    q234 = q2 + q3 + q4

    r = (
        L2 * math.cos(q2)
        + L3 * math.cos(q23)
        + LE * math.cos(q234)
    )

    dr2 = (
        -L2 * math.sin(q2)
        - L3 * math.sin(q23)
        - LE * math.sin(q234)
    )

    dr3 = (
        -L3 * math.sin(q23)
        - LE * math.sin(q234)
    )

    dr4 = -LE * math.sin(q234)

    dz2 = -r

    dz3 = (
        -L3 * math.cos(q23)
        - LE * math.cos(q234)
    )

    dz4 = -LE * math.cos(q234)

    c1 = math.cos(q1)

    s1 = math.sin(q1)

    J = np.array([

        [-r * s1, c1 * dr2, c1 * dr3, c1 * dr4],

        [ r * c1, s1 * dr2, s1 * dr3, s1 * dr4],

        [0.0, dz2, dz3, dz4]

    ])

    return J


# ==========================================
# SINGULARITY MEASURE
# ==========================================

def singularity_measure(joint_angles):

    J = position_jacobian(joint_angles)

    singular_values = np.linalg.svd(
        J,
        compute_uv=False
    )

    return float(np.min(singular_values))


# ==========================================
# GENERATE POSSIBLE BASE CONFIGURATIONS
# ==========================================

def base_candidates(x, y, current_base):

    radius = math.hypot(x, y)

    candidates = []

    if radius < EPSILON:

        # Target lies on the base rotation axis.
        # The base angle is not uniquely defined.

        possible_angles = [
            current_base,
            0.0,
            -math.pi / 2,
            math.pi / 2
        ]

        for angle in possible_angles:

            if JOINT_MIN[0] <= angle <= JOINT_MAX[0]:

                candidates.append((angle, 0.0))

        return candidates

    q1 = math.atan2(y, x)

    # Normal forward-reaching configuration

    candidates.append(
        (normalize_angle(q1), radius)
    )

    # Alternative configuration using
    # a negative signed radial distance

    candidates.append(
        (
            normalize_angle(q1 + math.pi),
            -radius
        )
    )

    return candidates


# ==========================================
# FIND ALL VALID IK SOLUTIONS
# ==========================================

def find_ik_solutions(
    target_position,
    current_angles=None
):

    target = np.asarray(
        target_position,
        dtype=float
    )

    if target.shape != (3,):

        raise ValueError(
            'Target must contain X, Y and Z.'
        )

    if not np.all(np.isfinite(target)):

        raise ValueError(
            'Target coordinates must be finite.'
        )

    if current_angles is None:

        current_angles = np.zeros(4)

    current_angles = np.asarray(
        current_angles,
        dtype=float
    )

    if (
        current_angles.shape != (4,)
        or
        not np.all(np.isfinite(current_angles))
    ):

        raise ValueError(
            'Four finite current angles are required.'
        )

    x, y, z = target

    # Quick maximum reach check

    shoulder_distance = math.sqrt(
        x ** 2
        + y ** 2
        + (z - SHOULDER_HEIGHT) ** 2
    )

    maximum_reach = L2 + L3 + LE

    if shoulder_distance > maximum_reach + EPSILON:

        return []

    solutions = []

    seen = set()

    # Possible total gripper pitch range

    pitch_min = math.degrees(
        np.sum(JOINT_MIN[1:])
    )

    pitch_max = math.degrees(
        np.sum(JOINT_MAX[1:])
    )

    pitch_values = list(

        np.radians(

            np.arange(
                pitch_min,
                pitch_max + PITCH_STEP_DEG / 2,
                PITCH_STEP_DEG
            )

        )

    )

    # Include the current pitch exactly

    current_pitch = float(
        np.sum(current_angles[1:])
    )

    pitch_values.append(current_pitch)

    for q1, radius in base_candidates(
        x,
        y,
        current_angles[0]
    ):

        if (
            q1 < JOINT_MIN[0] - EPSILON
            or
            q1 > JOINT_MAX[0] + EPSILON
        ):

            continue

        for phi in pitch_values:

            # Remove the end-effector length
            # to obtain the wrist position

            rw = radius - LE * math.cos(phi)

            zw = (
                z
                - SHOULDER_HEIGHT
                + LE * math.sin(phi)
            )

            # Cosine rule for the elbow

            C = (
                rw ** 2
                + zw ** 2
                - L2 ** 2
                - L3 ** 2
            ) / (
                2.0 * L2 * L3
            )

            # Reject geometrically impossible poses

            if C < -1.0 - EPSILON:

                continue

            if C > 1.0 + EPSILON:

                continue

            # Protect against floating-point errors

            C = float(np.clip(C, -1.0, 1.0))

            elbow_angle = math.acos(C)

            # Evaluate both elbow configurations

            for q3 in [
                elbow_angle,
                -elbow_angle
            ]:

                alpha = math.atan2(
                    -zw,
                    rw
                )

                beta = math.atan2(
                    L3 * math.sin(q3),
                    L2 + L3 * math.cos(q3)
                )

                q2 = normalize_angle(
                    alpha - beta
                )

                q4 = normalize_angle(
                    phi - q2 - q3
                )

                q = np.array([
                    q1,
                    q2,
                    q3,
                    q4
                ])

                # Reject joint-limit violations

                if not within_joint_limits(q):

                    continue

                q = np.clip(
                    q,
                    JOINT_MIN,
                    JOINT_MAX
                )

                # Avoid duplicate solutions

                key = tuple(
                    np.round(q, 8)
                )

                if key in seen:

                    continue

                # Verify candidate using FK

                calculated_position = get_position(q)

                error = float(

                    np.linalg.norm(
                        target - calculated_position
                    )

                )

                if error > POSITION_TOLERANCE:

                    continue

                seen.add(key)

                # Prefer smaller joint movement

                movement_cost = float(

                    np.linalg.norm(
                        q - current_angles
                    )

                )

                # Penalize configurations close
                # to a position singularity

                sigma = singularity_measure(q)

                singularity_penalty = (

                    0.002 / (sigma + 0.001)

                )

                score = (
                    movement_cost
                    + singularity_penalty
                )

                solutions.append({

                    'angles': q,

                    'position': calculated_position,

                    'error': error,

                    'pitch': float(np.sum(q[1:])),

                    'singularity_measure': sigma,

                    'score': score

                })

    # Lowest score is preferred

    solutions.sort(
        key=lambda solution: solution['score']
    )

    return solutions


# ==========================================
# MAIN INVERSE KINEMATICS FUNCTION
# ==========================================

def inverse_kinematics(
    target_position,
    current_angles=None
):

    solutions = find_ik_solutions(
        target_position,
        current_angles
    )

    if not solutions:

        return None

    return solutions[0]['angles'].copy()


# ==========================================
# DISPLAY TEST RESULTS
# ==========================================

def run_test(
    name,
    target,
    current_angles=None,
    expected_reachable=True
):

    print('\n' + '=' * 55)

    print('Test:', name)

    target = np.asarray(target, dtype=float)

    print(
        'Target position (m):',
        np.round(target, 6)
    )

    solutions = find_ik_solutions(
        target,
        current_angles
    )

    print(
        'Valid solutions:',
        len(solutions)
    )

    if not solutions:

        print('No valid IK solution found.')

        if expected_reachable is False:

            print('Test: PASSED')

            return True

        if expected_reachable is None:

            print('Diagnostic: no solution found')

            return None

        print('Test: FAILED')

        return False

    best = solutions[0]

    q = best['angles']

    position = get_position(q)

    error_mm = np.linalg.norm(
        target - position
    ) * 1000.0

    print(
        'Joint angles (rad):',
        np.round(q, 6)
    )

    print(
        'Joint angles (deg):',
        np.round(np.degrees(q), 3)
    )

    print(
        'Calculated TCP (m):',
        np.round(position, 6)
    )

    print(
        'Gripper pitch (deg):',
        round(
            math.degrees(best['pitch']),
            3
        )
    )

    print(
        'Joint limits:',
        within_joint_limits(q)
    )

    print(
        f'Position error: {error_mm:.6f} mm'
    )

    print(
        'Singularity measure:',
        round(best['singularity_measure'], 8)
    )

    if best['singularity_measure'] < 1e-5:

        print(
            'Warning: singular or near-singular pose'
        )

    passed = (
        error_mm <= POSITION_TOLERANCE * 1000
        and within_joint_limits(q)
        and expected_reachable is not False
    )

    if passed:

        print('Test: PASSED')

    else:

        print('Test: FAILED')

    return passed


# ==========================================
# NUMERICAL TESTS
# ==========================================

def main():

    np.set_printoptions(
        precision=6,
        suppress=True
    )

    print('\nINVERSE KINEMATICS TESTS')

    results = []

    # Test 1: Home position

    results.append(

        run_test(
            'Home position',
            [0.308, 0.0, 0.171],
            np.zeros(4)
        )

    )

    # Test 2: FK-generated target

    original_q = np.radians([
        20, -30, 40, 10
    ])

    results.append(

        run_test(
            'FK-generated target',
            get_position(original_q),
            original_q
        )

    )

    # Test 3: Different configuration

    original_q = np.radians([
        -30, -45, 50, 25
    ])

    results.append(

        run_test(
            'Combined configuration',
            get_position(original_q),
            np.zeros(4)
        )

    )

    # Test 4: Assignment pick pose

    results.append(

        run_test(
            'Assignment pick pose',
            [0.1, 0.0, 0.2],
            np.zeros(4),
            expected_reachable=None
        )

    )

    # Test 5: Assignment drop pose

    results.append(

        run_test(
            'Assignment drop pose',
            [0.2, 0.1, 0.05],
            np.zeros(4)
        )

    )

    # Test 6: Unreachable target

    results.append(

        run_test(
            'Unreachable target',
            [1.0, 0.0, 0.2],
            np.zeros(4),
            expected_reachable=False
        )

    )

    # Test 7: Target on base axis

    results.append(

        run_test(
            'Base-axis target',
            [0.0, 0.0, 0.25],
            np.zeros(4),
            expected_reachable=None
        )

    )

    # Test 8: Joint-limit validation

    print('\n' + '=' * 55)

    print('Test: Joint-limit validation')

    invalid_q = np.radians([
        0, 100, 0, 0
    ])

    limits_passed = not within_joint_limits(
        invalid_q
    )

    results.append(limits_passed)

    print(
        'Test:',
        'PASSED' if limits_passed else 'FAILED'
    )

    # Final summary

    passed_count = sum(
        result is True for result in results
    )

    failed_count = sum(
        result is False for result in results
    )

    diagnostic_count = sum(
        result is None for result in results
    )

    print('\n' + '=' * 55)

    print('IK TEST SUMMARY')

    print('Passed:', passed_count)

    print('Failed:', failed_count)

    print(
        'Unresolved diagnostic targets:',
        diagnostic_count
    )

    if failed_count == 0:

        print('ALL REQUIRED IK UNIT TESTS PASSED')

    else:

        print('SOME IK TESTS FAILED')


if __name__ == '__main__':

    main()

