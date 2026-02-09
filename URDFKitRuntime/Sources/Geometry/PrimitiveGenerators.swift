import Foundation
import simd

/// Utilities to generate MeshData for URDF primitive shapes.
public enum PrimitiveGenerators {
    /// Generate a box mesh.
    public static func box(sizeX: Float, sizeY: Float, sizeZ: Float) -> MeshData {
        let hx = sizeX / 2, hy = sizeY / 2, hz = sizeZ / 2
        // 8 corners
        let corners: [SIMD3<Float>] = [
            SIMD3<Float>(-hx, -hy, -hz), SIMD3<Float>( hx, -hy, -hz),
            SIMD3<Float>( hx,  hy, -hz), SIMD3<Float>(-hx,  hy, -hz),
            SIMD3<Float>(-hx, -hy,  hz), SIMD3<Float>( hx, -hy,  hz),
            SIMD3<Float>( hx,  hy,  hz), SIMD3<Float>(-hx,  hy,  hz),
        ]

        // 6 faces, 4 verts each with face normals → 24 positions, 24 normals
        struct FaceDef {
            let indices: [Int]
            let normal: SIMD3<Float>
        }

        let faces: [FaceDef] = [
            FaceDef(indices: [0, 1, 2, 3], normal: SIMD3<Float>( 0,  0, -1)), // back
            FaceDef(indices: [4, 7, 6, 5], normal: SIMD3<Float>( 0,  0,  1)), // front
            FaceDef(indices: [0, 4, 5, 1], normal: SIMD3<Float>( 0, -1,  0)), // bottom
            FaceDef(indices: [2, 6, 7, 3], normal: SIMD3<Float>( 0,  1,  0)), // top
            FaceDef(indices: [0, 3, 7, 4], normal: SIMD3<Float>(-1,  0,  0)), // left
            FaceDef(indices: [1, 5, 6, 2], normal: SIMD3<Float>( 1,  0,  0)), // right
        ]

        var positions: [SIMD3<Float>] = []
        var normals: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        positions.reserveCapacity(24)
        normals.reserveCapacity(24)
        indices.reserveCapacity(36)

        for face in faces {
            let base = UInt32(positions.count)
            for idx in face.indices {
                positions.append(corners[idx])
                normals.append(face.normal)
            }
            // Two triangles per quad
            indices.append(contentsOf: [base, base + 1, base + 2, base, base + 2, base + 3])
        }

        return MeshData(positions: positions, normals: normals, indices: indices)
    }

    /// Generate a cylinder mesh (along Z axis).
    public static func cylinder(radius: Float, length: Float, segments: Int = 24) -> MeshData {
        let halfLen = length / 2
        var positions: [SIMD3<Float>] = []
        var normals: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        positions.reserveCapacity((segments + 1) * 4 + 2)
        normals.reserveCapacity((segments + 1) * 4 + 2)
        indices.reserveCapacity(segments * 12)

        // Side vertices
        for i in 0...segments {
            let angle = Float(i) / Float(segments) * 2 * .pi
            let x = cos(angle) * radius
            let y = sin(angle) * radius
            let n = SIMD3<Float>(cos(angle), sin(angle), 0)

            positions.append(SIMD3<Float>(x, y, -halfLen))
            normals.append(n)
            positions.append(SIMD3<Float>(x, y,  halfLen))
            normals.append(n)
        }

        // Side indices
        for i in 0..<segments {
            let base = UInt32(i * 2)
            indices.append(contentsOf: [base, base + 1, base + 3, base, base + 3, base + 2])
        }

        // Cap centers
        let bottomCenter = UInt32(positions.count)
        positions.append(SIMD3<Float>(0, 0, -halfLen))
        normals.append(SIMD3<Float>(0, 0, -1))

        let topCenter = UInt32(positions.count)
        positions.append(SIMD3<Float>(0, 0, halfLen))
        normals.append(SIMD3<Float>(0, 0, 1))

        // Cap vertices and triangles
        let bottomBase = UInt32(positions.count)
        for i in 0...segments {
            let angle = Float(i) / Float(segments) * 2 * .pi
            positions.append(SIMD3<Float>(cos(angle) * radius, sin(angle) * radius, -halfLen))
            normals.append(SIMD3<Float>(0, 0, -1))
        }
        for i in 0..<segments {
            indices.append(contentsOf: [bottomCenter, bottomBase + UInt32(i + 1), bottomBase + UInt32(i)])
        }

        let topBase = UInt32(positions.count)
        for i in 0...segments {
            let angle = Float(i) / Float(segments) * 2 * .pi
            positions.append(SIMD3<Float>(cos(angle) * radius, sin(angle) * radius, halfLen))
            normals.append(SIMD3<Float>(0, 0, 1))
        }
        for i in 0..<segments {
            indices.append(contentsOf: [topCenter, topBase + UInt32(i), topBase + UInt32(i + 1)])
        }

        return MeshData(positions: positions, normals: normals, indices: indices)
    }

    /// Generate a sphere mesh.
    public static func sphere(radius: Float, stacks: Int = 16, slices: Int = 24) -> MeshData {
        var positions: [SIMD3<Float>] = []
        var normals: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        positions.reserveCapacity((stacks + 1) * (slices + 1))
        normals.reserveCapacity((stacks + 1) * (slices + 1))
        indices.reserveCapacity(stacks * slices * 6)

        for i in 0...stacks {
            let phi = Float(i) / Float(stacks) * .pi
            for j in 0...slices {
                let theta = Float(j) / Float(slices) * 2 * .pi
                let x = sin(phi) * cos(theta)
                let y = sin(phi) * sin(theta)
                let z = cos(phi)
                let n = SIMD3<Float>(x, y, z)
                positions.append(n * radius)
                normals.append(n)
            }
        }

        for i in 0..<stacks {
            for j in 0..<slices {
                let first = UInt32(i * (slices + 1) + j)
                let second = first + UInt32(slices + 1)
                indices.append(contentsOf: [first, second, first + 1])
                indices.append(contentsOf: [second, second + 1, first + 1])
            }
        }

        return MeshData(positions: positions, normals: normals, indices: indices)
    }
}
