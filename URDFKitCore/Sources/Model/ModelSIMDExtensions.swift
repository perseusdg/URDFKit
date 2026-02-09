import simd

public extension Axis {
    /// Axis as a SIMD vector (not normalized).
    var vector: SIMD3<Double> {
        SIMD3<Double>(xyz.x, xyz.y, xyz.z)
    }
}

public extension Origin {
    /// Translation as a SIMD vector.
    var translationVector: SIMD3<Double> {
        SIMD3<Double>(xyz.x, xyz.y, xyz.z)
    }
}

