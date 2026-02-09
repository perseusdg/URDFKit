import Foundation
import simd

// MARK: - RPY / Quaternion conversions

/// Convert roll-pitch-yaw (in radians) to a quaternion.
/// Convention: intrinsic ZYX (yaw around Z, then pitch around Y', then roll around X'').
public func rpyToQuaternion(roll: Double, pitch: Double, yaw: Double) -> simd_quatd {
    let cr = cos(roll / 2)
    let sr = sin(roll / 2)
    let cp = cos(pitch / 2)
    let sp = sin(pitch / 2)
    let cy = cos(yaw / 2)
    let sy = sin(yaw / 2)

    let w = cr * cp * cy + sr * sp * sy
    let x = sr * cp * cy - cr * sp * sy
    let y = cr * sp * cy + sr * cp * sy
    let z = cr * cp * sy - sr * sp * cy

    return simd_quatd(ix: x, iy: y, iz: z, r: w)
}

/// Convert a quaternion to roll-pitch-yaw (radians), intrinsic ZYX convention.
public func quaternionToRPY(_ q: simd_quatd) -> (roll: Double, pitch: Double, yaw: Double) {
    let x = q.imag.x
    let y = q.imag.y
    let z = q.imag.z
    let w = q.real

    // Roll (X-axis rotation)
    let sinrCosp = 2 * (w * x + y * z)
    let cosrCosp = 1 - 2 * (x * x + y * y)
    let roll = atan2(sinrCosp, cosrCosp)

    // Pitch (Y-axis rotation)
    let sinp = 2 * (w * y - z * x)
    let pitch: Double
    if abs(sinp) >= 1 {
        pitch = copysign(Double.pi / 2, sinp) // Gimbal lock
    } else {
        pitch = asin(sinp)
    }

    // Yaw (Z-axis rotation)
    let sinyCosp = 2 * (w * z + x * y)
    let cosyCosp = 1 - 2 * (y * y + z * z)
    let yaw = atan2(sinyCosp, cosyCosp)

    return (roll, pitch, yaw)
}

/// Create a quaternion from axis-angle representation.
public func axisAngleToQuaternion(axis: SIMD3<Double>, angle: Double) -> simd_quatd {
    let normalizedAxis = simd_normalize(axis)
    let halfAngle = angle / 2
    let sinHalf = sin(halfAngle)
    return simd_quatd(
        ix: normalizedAxis.x * sinHalf,
        iy: normalizedAxis.y * sinHalf,
        iz: normalizedAxis.z * sinHalf,
        r: cos(halfAngle)
    )
}

/// Create a Transform3D from URDF origin (xyz + rpy).
public func transformFromOrigin(
    xyz: (x: Double, y: Double, z: Double),
    rpy: (roll: Double, pitch: Double, yaw: Double)
) -> Transform3D {
    let q = rpyToQuaternion(roll: rpy.roll, pitch: rpy.pitch, yaw: rpy.yaw)
    return Transform3D(
        translation: SIMD3<Double>(xyz.x, xyz.y, xyz.z),
        rotation: q
    )
}

/// Convert a quaternion to a 4×4 matrix.
public func quaternionToMatrix(_ q: simd_quatd) -> simd_double4x4 {
    let rot3x3 = simd_matrix3x3(q)
    return simd_double4x4(
        SIMD4<Double>(rot3x3.columns.0, 0),
        SIMD4<Double>(rot3x3.columns.1, 0),
        SIMD4<Double>(rot3x3.columns.2, 0),
        SIMD4<Double>(0, 0, 0, 1)
    )
}
