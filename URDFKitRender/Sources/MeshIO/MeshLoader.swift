import Foundation
import simd
import URDFKitCore
import URDFKitRuntime

public enum MeshScaleMode: Sendable {
    /// Return raw mesh data and apply `MeshRef.scale` at render time (e.g. `Entity.scale`).
    case renderTime
    /// Return a new MeshData with vertices multiplied by `MeshRef.scale`.
    case baked
}

/// Composes multiple `MeshImporter`s and provides caching and URI resolution.
public final class MeshLoader: @unchecked Sendable {
    private let importers: [MeshImporter]
    private let cache: MeshCache

    public init(importers: [MeshImporter], cache: MeshCache = MeshCache()) {
        self.importers = importers
        self.cache = cache
    }

    /// Load raw mesh data for a URI, resolving via the given resolver.
    ///
    /// The raw mesh is cached by resolved URL only (scale is ignored).
    public func loadMeshRaw(for uri: String, resolver: AssetResolver) async throws -> MeshData {
        let url = try resolver.resolve(uri)

        if let cached = cache.get(url: url) {
            return cached
        }

        // Find an importer
        let ext = url.pathExtension.lowercased()
        guard let importer = importers.first(where: { $0.canLoad(fileExtension: ext) }) else {
            throw MeshLoadError.unsupportedFormat(ext)
        }

        // Check file exists
        guard FileManager.default.fileExists(atPath: url.path) else {
            throw MeshLoadError.fileNotFound(url)
        }

        // Load raw
        let mesh = try await importer.load(url: url)

        // Cache raw
        cache.set(url: url, mesh: mesh)

        return mesh
    }

    /// Load mesh data for a `MeshRef`.
    ///
    /// - Parameters:
    ///   - mode: `.renderTime` returns the raw mesh and expects the caller to apply `MeshRef.scale`.
    ///           `.baked` returns scaled vertex data and may cache the baked result by (url, scale).
    public func loadMesh(
        for meshRef: MeshRef,
        resolver: AssetResolver,
        mode: MeshScaleMode = .renderTime
    ) async throws -> MeshData {
        let url = try resolver.resolve(meshRef.uri)
        let raw = try await loadMeshRaw(for: meshRef.uri, resolver: resolver)

        guard let scale = meshRef.scale else {
            return raw
        }

        switch mode {
        case .renderTime:
            return raw
        case .baked:
            if let cached = cache.get(url: url, scale: scale) {
                return cached
            }
            let scaled = raw.scaled(by: SIMD3<Float>(Float(scale.x), Float(scale.y), Float(scale.z)))
            cache.set(url: url, scale: scale, mesh: scaled)
            return scaled
        }
    }

    /// Clear the mesh cache.
    public func clearCache() {
        cache.clear()
    }
}
