import Foundation
import simd

/// Renderer-agnostic mesh data container.
public struct MeshData: Sendable {
    /// Vertex positions.
    public var positions: [SIMD3<Float>]
    /// Per-vertex normals (optional).
    public var normals: [SIMD3<Float>]?
    /// Per-vertex UV coordinates (optional).
    public var uvs: [SIMD2<Float>]?
    /// Triangle indices (every 3 indices form a triangle).
    public var indices: [UInt32]
    /// Axis-aligned bounding box.
    public var bounds: AABB

    public init(
        positions: [SIMD3<Float>],
        normals: [SIMD3<Float>]? = nil,
        uvs: [SIMD2<Float>]? = nil,
        indices: [UInt32],
        bounds: AABB? = nil
    ) {
        self.positions = positions
        self.normals = normals
        self.uvs = uvs
        self.indices = indices
        self.bounds = bounds ?? AABB.compute(from: positions)
    }

    /// Number of triangles.
    public var triangleCount: Int { indices.count / 3 }
    /// Number of vertices.
    public var vertexCount: Int { positions.count }

    /// Returns a new MeshData with scaled positions.
    public func scaled(by scale: SIMD3<Float>) -> MeshData {
        let newPositions = positions.map { $0 * scale }
        
        // Correcting normals for non-uniform scale:
        // n' = normalize( (S^-1)^T * n ) = normalize( (1/S) * n )
        var newNormals: [SIMD3<Float>]? = nil
        if let oldNormals = normals {
             newNormals = oldNormals.map { n in
                let nPrime = n / scale
                return simd_normalize(nPrime)
            }
        }
        
        return MeshData(
            positions: newPositions,
            normals: newNormals,
            uvs: uvs,
            indices: indices
        )
    }
}

/// Axis-aligned bounding box.
public struct AABB: Sendable, Equatable {
    public var min: SIMD3<Float>
    public var max: SIMD3<Float>

    public init(min: SIMD3<Float>, max: SIMD3<Float>) {
        self.min = min
        self.max = max
    }

    public static let zero = AABB(min: .zero, max: .zero)

    /// Compute AABB from a set of points.
    public static func compute(from positions: [SIMD3<Float>]) -> AABB {
        guard let first = positions.first else { return .zero }
        var lo = first
        var hi = first
        for p in positions {
            lo = simd.min(lo, p)
            hi = simd.max(hi, p)
        }
        return AABB(min: lo, max: hi)
    }

    /// Size of the bounding box.
    public var size: SIMD3<Float> { max - min }

    /// Center of the bounding box.
    public var center: SIMD3<Float> { (min + max) / 2 }
}
