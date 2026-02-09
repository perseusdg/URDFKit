import Foundation
import simd

/// A 3D rigid-body transform (translation + rotation).
public struct Transform3D: Sendable, Equatable {
    /// Translation vector.
    public var translation: SIMD3<Double>
    /// Rotation as a quaternion (x, y, z, w).
    public var rotation: simd_quatd

    /// Identity transform.
    public static let identity = Transform3D(
        translation: .zero,
        rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
    )

    public init(translation: SIMD3<Double>, rotation: simd_quatd) {
        self.translation = translation
        self.rotation = rotation
    }

    /// Initialize from a 4×4 homogeneous matrix.
    public init(matrix: simd_double4x4) {
        self.translation = SIMD3<Double>(matrix.columns.3.x, matrix.columns.3.y, matrix.columns.3.z)
        let rotMatrix = simd_double3x3(
            SIMD3<Double>(matrix.columns.0.x, matrix.columns.0.y, matrix.columns.0.z),
            SIMD3<Double>(matrix.columns.1.x, matrix.columns.1.y, matrix.columns.1.z),
            SIMD3<Double>(matrix.columns.2.x, matrix.columns.2.y, matrix.columns.2.z)
        )
        self.rotation = simd_quatd(rotMatrix)
    }

    /// Convert to a 4×4 homogeneous matrix.
    public var matrix: simd_double4x4 {
        let rot3x3 = simd_matrix3x3(rotation)
        return simd_double4x4(
            SIMD4<Double>(rot3x3.columns.0, 0),
            SIMD4<Double>(rot3x3.columns.1, 0),
            SIMD4<Double>(rot3x3.columns.2, 0),
            SIMD4<Double>(translation, 1)
        )
    }

    /// Compose two transforms: self * other.
    public func composed(with other: Transform3D) -> Transform3D {
        let newRotation = self.rotation * other.rotation
        let rotatedTranslation = self.rotation.act(other.translation)
        return Transform3D(
            translation: self.translation + rotatedTranslation,
            rotation: newRotation
        )
    }

    /// Inverse of this transform.
    public var inverse: Transform3D {
        let invRotation = rotation.inverse
        let invTranslation = invRotation.act(-translation)
        return Transform3D(translation: invTranslation, rotation: invRotation)
    }
}
