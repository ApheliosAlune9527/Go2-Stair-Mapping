"""Rigid transforms for the Go2 EDU, with p_A = R_AB p_B + t_AB."""

import numpy as np

STANDING_BASE_HEIGHT_M = 0.359
FOOTPRINT = ((0.35, 0.155), (0.35, -0.155), (-0.35, -0.155), (-0.35, 0.155))
IDENTITY_QUATERNION = (0.0, 0.0, 0.0, 1.0)
BASE_TO_LIVOX_TRANSLATION = (0.2512, 0.0350, 0.1347)
BASE_TO_LIVOX_QUATERNION = (-0.011491, 0.115074, 0.036558, 0.992617)
LIVOX_TO_CAMERA_LINK_TRANSLATION = (0.2095, 0.0185, 0.0128)
LIVOX_TO_CAMERA_LINK_QUATERNION = (-0.014716, -0.250752, -0.007753, 0.967908)
IMU_FROM_LIVOX_TRANSLATION = (-0.011, -0.02329, 0.04412)
MAP_TO_CAMERA_INIT_TRANSLATION = (0.0, 0.0, 0.494)
RCL = (
    (-0.016168, -0.999579, 0.024077),
    (0.481680, -0.028888, -0.875871),
    (0.876198, -0.002564, 0.481944),
)
PCL = (0.036319, -0.089083, -0.189499)


def quaternion_to_rotation_matrix(quaternion_xyzw):
    quaternion = np.asarray(quaternion_xyzw, dtype=float)
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all():
        raise ValueError("Expected a finite quaternion in [x, y, z, w] order")
    norm = np.linalg.norm(quaternion)
    if not np.isfinite(norm) or norm == 0.0:
        raise ValueError("Quaternion must have a finite, nonzero norm")
    x, y, z, w = quaternion / norm
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def rotation_matrix_to_quaternion(rotation):
    """Return [x, y, z, w] with a non-negative scalar component."""
    r = np.asarray(rotation, dtype=float)
    trace = np.trace(r)
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], s*s / 4]) / s
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k])
        q = np.empty(4)
        q[i] = s / 4.0
        q[j] = (r[j, i] + r[i, j]) / s
        q[k] = (r[k, i] + r[i, k]) / s
        q[3] = (r[k, j] - r[j, k]) / s
    q /= np.linalg.norm(q)
    return -q if q[3] < 0.0 else q


def make_transform(translation, quaternion_xyzw=IDENTITY_QUATERNION):
    translation = np.asarray(translation, dtype=float)
    if translation.shape != (3,) or not np.isfinite(translation).all():
        raise ValueError("Expected a finite three-component translation")
    transform = np.eye(4)
    transform[:3, :3] = quaternion_to_rotation_matrix(quaternion_xyzw)
    transform[:3, 3] = translation
    return transform


def invert_transform(transform):
    """Invert a rigid 4x4 transform using its orthonormal rotation."""
    inverse = np.eye(4)
    inverse[:3, :3] = transform[:3, :3].T
    inverse[:3, 3] = -inverse[:3, :3] @ transform[:3, 3]
    return inverse


def compose_transforms(*transforms):
    """Compose successive frame transforms, left to right."""
    result = np.eye(4)
    for transform in transforms:
        result = result @ transform
    return result


def cross_product_matrix(vector):
    """Return a matrix S such that S @ w equals vector cross w."""
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def twist_transform_matrix(transform_a_b):
    """Map a twist at A's origin in A axes to one at B's origin in B axes."""
    rotation_b_a = transform_a_b[:3, :3].T
    jacobian = np.zeros((6, 6))
    jacobian[:3, :3] = rotation_b_a
    jacobian[3:, 3:] = rotation_b_a
    # In A, the velocity of B is v_A + omega_A cross t_AB.
    jacobian[:3, 3:] = -rotation_b_a @ cross_product_matrix(transform_a_b[:3, 3])
    return jacobian


def transform_twist(linear, angular, transform_a_b):
    twist = np.concatenate((linear, angular)).astype(float)
    if twist.shape != (6,) or not np.isfinite(twist).all():
        raise ValueError("Expected finite linear and angular velocity vectors")
    shifted = twist_transform_matrix(transform_a_b) @ twist
    return shifted[:3], shifted[3:]


T_BL = make_transform(BASE_TO_LIVOX_TRANSLATION, BASE_TO_LIVOX_QUATERNION)
T_LIVOX_BASE = invert_transform(T_BL)
T_LIVOX_CAMERA_LINK = make_transform(LIVOX_TO_CAMERA_LINK_TRANSLATION, LIVOX_TO_CAMERA_LINK_QUATERNION)
T_MAP_CAMERA_INIT = make_transform(MAP_TO_CAMERA_INIT_TRANSLATION)
T_AFT_MAPPED_LIVOX = make_transform(IMU_FROM_LIVOX_TRANSLATION)
T_AFT_MAPPED_BASE = compose_transforms(T_AFT_MAPPED_LIVOX, T_LIVOX_BASE)


def static_tf_arguments():
    """Return the four named cli argument sets for static_transform_publisher."""
    edges = (
        ("map", "camera_init", MAP_TO_CAMERA_INIT_TRANSLATION, IDENTITY_QUATERNION),
        ("aft_mapped", "livox_frame", IMU_FROM_LIVOX_TRANSLATION, IDENTITY_QUATERNION),
        ("livox_frame", "base_link", T_LIVOX_BASE[:3, 3], rotation_matrix_to_quaternion(T_LIVOX_BASE[:3, :3])),
        ("livox_frame", "camera_link", LIVOX_TO_CAMERA_LINK_TRANSLATION, LIVOX_TO_CAMERA_LINK_QUATERNION),
    )
    for parent, child, (x, y, z), (qx, qy, qz, qw) in edges:
        yield child, [
            "--x", str(float(x)), "--y", str(float(y)), "--z", str(float(z)),
            "--qx", str(float(qx)), "--qy", str(float(qy)), "--qz", str(float(qz)), "--qw", str(float(qw)),
            "--frame-id", parent, "--child-frame-id", child,
        ]
