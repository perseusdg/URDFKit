import Testing
import Foundation
@testable import URDFKitRender
import URDFKitRuntime

@Suite("MeshIO Tests")
struct MeshIOTests {
    @Test("MeshCache stores and retrieves")
    func testMeshCache() {
        let cache = MeshCache()
        let url = URL(fileURLWithPath: "/tmp/test.obj")
        let mesh = MeshData(
            positions: [SIMD3<Float>(0, 0, 0), SIMD3<Float>(1, 0, 0), SIMD3<Float>(0, 1, 0)],
            indices: [0, 1, 2]
        )
        #expect(cache.get(url: url) == nil)
        cache.set(url: url, mesh: mesh)
        #expect(cache.get(url: url) != nil)
        #expect(cache.count == 1)
        cache.clear()
        #expect(cache.count == 0)
    }

    @Test("MeshCache distinguishes scaled entries")
    func testMeshCacheScaleKey() {
        let cache = MeshCache()
        let url = URL(fileURLWithPath: "/tmp/test.obj")

        let meshA = MeshData(
            positions: [SIMD3<Float>(10, 0, 0), SIMD3<Float>(0, 10, 0), SIMD3<Float>(0, 0, 10)],
            indices: [0, 1, 2]
        )
        let meshB = MeshData(
            positions: [SIMD3<Float>(20, 0, 0), SIMD3<Float>(0, 20, 0), SIMD3<Float>(0, 0, 20)],
            indices: [0, 1, 2]
        )

        cache.set(url: url, scale: nil, mesh: meshA)
        cache.set(url: url, scale: (x: 0.001, y: 0.001, z: 0.001), mesh: meshB)

        #expect(cache.count == 2)
        #expect(cache.get(url: url)?.positions.first?.x == 10)
        #expect(cache.get(url: url, scale: (x: 0.001, y: 0.001, z: 0.001))?.positions.first?.x == 20)
    }
}
