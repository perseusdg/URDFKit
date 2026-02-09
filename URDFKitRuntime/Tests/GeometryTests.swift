import Testing
import simd
@testable import URDFKitRuntime

@Suite("Geometry Tests")
struct GeometryTests {
    @Test("AABB compute from points")
    func testAABBCompute() {
        let points: [SIMD3<Float>] = [
            SIMD3<Float>(-1, 0, 0),
            SIMD3<Float>(1, 2, 3),
            SIMD3<Float>(0, -1, 1),
        ]
        let aabb = AABB.compute(from: points)
        #expect(aabb.min == SIMD3<Float>(-1, -1, 0))
        #expect(aabb.max == SIMD3<Float>(1, 2, 3))
    }

    @Test("Box primitive generates valid mesh")
    func testBoxPrimitive() {
        let mesh = PrimitiveGenerators.box(sizeX: 1, sizeY: 1, sizeZ: 1)
        #expect(mesh.vertexCount == 24) // 6 faces × 4 vertices
        #expect(mesh.triangleCount == 12) // 6 faces × 2 triangles
        #expect(mesh.normals?.count == 24)
    }

    @Test("Cylinder primitive generates valid mesh")
    func testCylinderPrimitive() {
        let mesh = PrimitiveGenerators.cylinder(radius: 0.5, length: 1.0, segments: 8)
        #expect(mesh.vertexCount > 0)
        #expect(mesh.triangleCount > 0)
        #expect(mesh.indices.count % 3 == 0)
    }

    @Test("Sphere primitive generates valid mesh")
    func testSpherePrimitive() {
        let mesh = PrimitiveGenerators.sphere(radius: 1.0, stacks: 8, slices: 12)
        #expect(mesh.vertexCount > 0)
        #expect(mesh.triangleCount > 0)
        #expect(mesh.indices.count % 3 == 0)
    }

    @Test("AABB size and center")
    func testAABBSizeCenter() {
        let aabb = AABB(min: SIMD3<Float>(-1, -2, -3), max: SIMD3<Float>(1, 2, 3))
        #expect(aabb.size == SIMD3<Float>(2, 4, 6))
        #expect(aabb.center == SIMD3<Float>(0, 0, 0))
    }

    @Test("Empty positions AABB")
    func testEmptyAABB() {
        let aabb = AABB.compute(from: [])
        #expect(aabb == .zero)
    }
}
