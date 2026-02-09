import Testing
import Foundation
@testable import URDFKitCore

@Suite("AssetResolver Tests")
struct AssetResolverTests {
    @Test("Resolve relative path")
    func testRelativePath() throws {
        let base = URL(fileURLWithPath: "/robots/my_robot/")
        let resolver = AssetResolver(baseURL: base)
        let resolved = try resolver.resolve("meshes/link.stl")
        #expect(resolved.path.hasSuffix("robots/my_robot/meshes/link.stl"))
    }

    @Test("Resolve package:// URI")
    func testPackageURI() throws {
        let base = URL(fileURLWithPath: "/tmp/")
        let resolver = AssetResolver(
            baseURL: base,
            packageMap: ["my_robot": URL(fileURLWithPath: "/ros_ws/src/my_robot/")]
        )
        let resolved = try resolver.resolve("package://my_robot/meshes/link.stl")
        #expect(resolved.path.hasSuffix("ros_ws/src/my_robot/meshes/link.stl"))
    }

    @Test("Unknown package throws")
    func testUnknownPackage() {
        let resolver = AssetResolver(baseURL: URL(fileURLWithPath: "/tmp/"))
        #expect(throws: AssetResolverError.self) {
            try resolver.resolve("package://unknown_pkg/mesh.stl")
        }
    }

    @Test("File URI passes through")
    func testFileURI() throws {
        let resolver = AssetResolver(baseURL: URL(fileURLWithPath: "/tmp/"))
        let resolved = try resolver.resolve("file:///absolute/path/mesh.stl")
        #expect(resolved.path == "/absolute/path/mesh.stl")
    }

    @Test("Invalid package URI throws")
    func testInvalidPackageURI() {
        let resolver = AssetResolver(baseURL: URL(fileURLWithPath: "/tmp/"))
        #expect(throws: AssetResolverError.self) {
            try resolver.resolve("package://noslash")
        }
    }
}
