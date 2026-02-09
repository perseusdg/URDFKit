import Foundation

/// Errors from asset resolution.
public enum AssetResolverError: Error, Sendable, CustomStringConvertible {
    case unknownPackage(String)
    case invalidURI(String)
    case fileNotFound(URL)

    public var description: String {
        switch self {
        case .unknownPackage(let pkg):
            return "Unknown package '\(pkg)' in package:// URI. Register it in the packageMap."
        case .invalidURI(let uri):
            return "Invalid mesh URI: '\(uri)'"
        case .fileNotFound(let url):
            return "File not found: \(url.path)"
        }
    }
}

/// Resolves mesh URIs (package:// and relative) to local file URLs.
public struct AssetResolver: Sendable {
    /// Base URL for resolving relative paths (typically the directory containing the URDF file).
    public let baseURL: URL
    /// Map from package name → local directory URL.
    public let packageMap: [String: URL]

    public init(baseURL: URL, packageMap: [String: URL] = [:]) {
        self.baseURL = baseURL
        self.packageMap = packageMap
    }

    /// Resolve a mesh URI string to a local file URL.
    ///
    /// Supports:
    /// - `package://<package_name>/<path>` — uses `packageMap`
    /// - Relative paths — resolved against `baseURL`
    /// - `file://` URLs — used directly
    public func resolve(_ uri: String) throws -> URL {
        if uri.hasPrefix("package://") {
            return try resolvePackageURI(uri)
        } else if uri.hasPrefix("file://") {
            guard let url = URL(string: uri) else {
                throw AssetResolverError.invalidURI(uri)
            }
            return url
        } else {
            // Relative path
            return baseURL.appendingPathComponent(uri)
        }
    }

    private func resolvePackageURI(_ uri: String) throws -> URL {
        // package://package_name/path/to/file.stl
        let stripped = String(uri.dropFirst("package://".count))
        guard let slashIndex = stripped.firstIndex(of: "/") else {
            throw AssetResolverError.invalidURI(uri)
        }
        let packageName = String(stripped[stripped.startIndex..<slashIndex])
        let relativePath = String(stripped[stripped.index(after: slashIndex)...])

        guard let packageRoot = packageMap[packageName] else {
            throw AssetResolverError.unknownPackage(packageName)
        }

        return packageRoot.appendingPathComponent(relativePath)
    }

    /// Resolve all mesh URIs in a robot model, returning a map of URI → resolved URL.
    public func resolveAll(in robot: RobotModel) -> [(uri: String, result: Result<URL, any Error>)] {
        var results: [(uri: String, result: Result<URL, any Error>)] = []
        for link in robot.links {
            for visual in link.visuals {
                if case .mesh(let ref) = visual.geometry {
                    do {
                        let url = try resolve(ref.uri)
                        results.append((ref.uri, .success(url)))
                    } catch {
                        results.append((ref.uri, .failure(error)))
                    }
                }
            }
        }
        return results
    }
}
