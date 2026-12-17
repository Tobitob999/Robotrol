import math


def identity():
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def matmul(a, b):
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            s = 0.0
            for k in range(4):
                s += a[i][k] * b[k][j]
            out[i][j] = s
    return out


def make_transform(R, t):
    return [
        [R[0][0], R[0][1], R[0][2], float(t[0])],
        [R[1][0], R[1][1], R[1][2], float(t[1])],
        [R[2][0], R[2][1], R[2][2], float(t[2])],
        [0.0, 0.0, 0.0, 1.0],
    ]


def extract_translation(T):
    return [T[0][3], T[1][3], T[2][3]]


def extract_rotation(T):
    return [
        [T[0][0], T[0][1], T[0][2]],
        [T[1][0], T[1][1], T[1][2]],
        [T[2][0], T[2][1], T[2][2]],
    ]


def transform_point(T, p):
    return [
        T[0][0] * p[0] + T[0][1] * p[1] + T[0][2] * p[2] + T[0][3],
        T[1][0] * p[0] + T[1][1] * p[1] + T[1][2] * p[2] + T[1][3],
        T[2][0] * p[0] + T[2][1] * p[1] + T[2][2] * p[2] + T[2][3],
    ]


def invert_transform(T):
    R = extract_rotation(T)
    t = extract_translation(T)
    Rt = [
        [R[0][0], R[1][0], R[2][0]],
        [R[0][1], R[1][1], R[2][1]],
        [R[0][2], R[1][2], R[2][2]],
    ]
    t_inv = [
        -(Rt[0][0] * t[0] + Rt[0][1] * t[1] + Rt[0][2] * t[2]),
        -(Rt[1][0] * t[0] + Rt[1][1] * t[1] + Rt[1][2] * t[2]),
        -(Rt[2][0] * t[0] + Rt[2][1] * t[1] + Rt[2][2] * t[2]),
    ]
    return make_transform(Rt, t_inv)


def normalize_vector(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if n < 1e-9:
        return None
    return [v[0] / n, v[1] / n, v[2] / n]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def rotation_matrix_from_quaternion(q):
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    if n < 1e-9:
        return [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    s = 2.0 / n
    xx = x * x * s
    yy = y * y * s
    zz = z * z * s
    xy = x * y * s
    xz = x * z * s
    yz = y * z * s
    wx = w * x * s
    wy = w * y * s
    wz = w * z * s
    return [
        [1.0 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1.0 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1.0 - (xx + yy)],
    ]


def rpy_from_matrix(T):
    """Extract ZYX Euler angles (degrees) from a 4×4 homogeneous transform."""
    R = extract_rotation(T)
    sy = math.sqrt(R[0][0] * R[0][0] + R[1][0] * R[1][0])
    if sy > 1e-6:
        roll = math.degrees(math.atan2(R[2][1], R[2][2]))
        pitch = math.degrees(math.atan2(-R[2][0], sy))
        yaw = math.degrees(math.atan2(R[1][0], R[0][0]))
    else:
        roll = math.degrees(math.atan2(-R[1][2], R[1][1]))
        pitch = math.degrees(math.atan2(-R[2][0], sy))
        yaw = 0.0
    return roll, pitch, yaw


def quaternion_from_rotation_matrix(R):
    t = R[0][0] + R[1][1] + R[2][2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2][1] - R[1][2]) / s
        y = (R[0][2] - R[2][0]) / s
        z = (R[1][0] - R[0][1]) / s
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0
        w = (R[2][1] - R[1][2]) / s
        x = 0.25 * s
        y = (R[0][1] + R[1][0]) / s
        z = (R[0][2] + R[2][0]) / s
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0
        w = (R[0][2] - R[2][0]) / s
        x = (R[0][1] + R[1][0]) / s
        y = 0.25 * s
        z = (R[1][2] + R[2][1]) / s
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0
        w = (R[1][0] - R[0][1]) / s
        x = (R[0][2] + R[2][0]) / s
        y = (R[1][2] + R[2][1]) / s
        z = 0.25 * s
    return [x, y, z, w]
