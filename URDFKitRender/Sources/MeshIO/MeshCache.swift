import Foundation
import URDFKitRuntime

/// In-memory cache for loaded meshes, keyed by resolved URL.
public final class MeshCache: @unchecked Sendable {
    private var cache: [String: MeshData] = [:]
    private let lock = NSLock()

    public init() {}

    /// Generate a cache key from a URL.
    private func key(for url: URL, scale: (x: Double, y: Double, z: Double)?) -> String {
        let path = url.standardizedFileURL.path
        guard let scale else { return path }
        return path + "|s=\(scale.x.bitPattern),\(scale.y.bitPattern),\(scale.z.bitPattern)"
    }

    private func key(for url: URL) -> String {
        key(for: url, scale: nil)
    }

    /// Retrieve a cached mesh, or nil if not cached.
    public func get(url: URL) -> MeshData? {
        let k = key(for: url)
        lock.lock()
        defer { lock.unlock() }
        return cache[k]
    }

    /// Store a mesh in the cache.
    public func set(url: URL, mesh: MeshData) {
        let k = key(for: url)
        lock.lock()
        defer { lock.unlock() }
        cache[k] = mesh
    }

    /// Retrieve a cached mesh for a URL + optional scale, or nil if not cached.
    public func get(url: URL, scale: (x: Double, y: Double, z: Double)?) -> MeshData? {
        let k = key(for: url, scale: scale)
        lock.lock()
        defer { lock.unlock() }
        return cache[k]
    }

    /// Store a mesh for a URL + optional scale.
    public func set(url: URL, scale: (x: Double, y: Double, z: Double)?, mesh: MeshData) {
        let k = key(for: url, scale: scale)
        lock.lock()
        defer { lock.unlock() }
        cache[k] = mesh
    }

    /// Clear all cached meshes.
    public func clear() {
        lock.lock()
        defer { lock.unlock() }
        cache.removeAll()
    }

    /// Number of cached entries.
    public var count: Int {
        lock.lock()
        defer { lock.unlock() }
        return cache.count
    }
}
