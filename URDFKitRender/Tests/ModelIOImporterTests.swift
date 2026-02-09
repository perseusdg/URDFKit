import Testing
import Foundation
@testable import URDFKitRender
import URDFKitRuntime

@Suite("ModelIO Importer Tests")
struct ModelIOImporterTests {
    let importer = ModelIOMeshImporter()

    @Test("Can load OBJ and STL extensions")
    func testCanLoad() {
        #expect(importer.canLoad(fileExtension: "obj") == true)
        #expect(importer.canLoad(fileExtension: "OBJ") == true)
        #expect(importer.canLoad(fileExtension: "stl") == true)
        #expect(importer.canLoad(fileExtension: "STL") == true)
        #expect(importer.canLoad(fileExtension: "fbx") == false)
        #expect(importer.canLoad(fileExtension: "usdz") == false)
    }

    @Test("Load OBJ fixture")
    func testLoadOBJ() async throws {
        let url = Bundle.module.url(forResource: "test_quad", withExtension: "obj", subdirectory: "Fixtures")!
        let mesh = try await importer.load(url: url)

        #expect(mesh.vertexCount > 0)
        #expect(mesh.triangleCount > 0)
        #expect(mesh.indices.count % 3 == 0)
        // Our quad has 4 vertices, 2 triangles → at least those
        #expect(mesh.bounds.size.x > 0 || mesh.bounds.size.y > 0)
    }
}
