import Foundation
import URDFKitRuntime

/// Protocol for mesh file importers.
public protocol MeshImporter: Sendable {
    /// Returns true if this importer can load files with the given extension.
    func canLoad(fileExtension: String) -> Bool

    /// Load a mesh file and return render-agnostic mesh data.
    func load(url: URL) async throws -> MeshData
}

/// Errors from mesh loading.
public enum MeshLoadError: Error, Sendable, CustomStringConvertible {
    case unsupportedFormat(String)
    case fileNotFound(URL)
    case importFailed(String)
    case emptyMesh(URL)

    public var description: String {
        switch self {
        case .unsupportedFormat(let ext):
            return "No mesh importer available for format: .\(ext)"
        case .fileNotFound(let url):
            return "Mesh file not found: \(url.path)"
        case .importFailed(let detail):
            return "Mesh import failed: \(detail)"
        case .emptyMesh(let url):
            return "Mesh file loaded but contained no vertices: \(url.path)"
        }
    }
}
