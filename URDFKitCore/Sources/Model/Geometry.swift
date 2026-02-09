import Foundation

/// Origin (pose) specified by xyz translation and rpy rotation.
public struct Origin: Sendable, Equatable {
    /// Translation (x, y, z) in meters.
    public var xyz: (x: Double, y: Double, z: Double)
    /// Rotation in roll-pitch-yaw (radians).
    public var rpy: (roll: Double, pitch: Double, yaw: Double)

    public init(
        xyz: (x: Double, y: Double, z: Double) = (0, 0, 0),
        rpy: (roll: Double, pitch: Double, yaw: Double) = (0, 0, 0)
    ) {
        self.xyz = xyz
        self.rpy = rpy
    }

    public static func == (lhs: Origin, rhs: Origin) -> Bool {
        lhs.xyz.x == rhs.xyz.x && lhs.xyz.y == rhs.xyz.y && lhs.xyz.z == rhs.xyz.z &&
        lhs.rpy.roll == rhs.rpy.roll && lhs.rpy.pitch == rhs.rpy.pitch && lhs.rpy.yaw == rhs.rpy.yaw
    }
}

/// The shape of a geometry element.
public enum Geometry: Sendable, Equatable {
    case box(size: (x: Double, y: Double, z: Double))
    case cylinder(radius: Double, length: Double)
    case sphere(radius: Double)
    case mesh(MeshRef)

    public static func == (lhs: Geometry, rhs: Geometry) -> Bool {
        switch (lhs, rhs) {
        case let (.box(a), .box(b)):
            return a.x == b.x && a.y == b.y && a.z == b.z
        case let (.cylinder(ar, al), .cylinder(br, bl)):
            return ar == br && al == bl
        case let (.sphere(a), .sphere(b)):
            return a == b
        case let (.mesh(a), .mesh(b)):
            return a == b
        default:
            return false
        }
    }
}

/// Reference to an external mesh file.
public struct MeshRef: Sendable, Equatable {
    /// Original URI from URDF (e.g. "package://robot/meshes/link.stl").
    public var uri: String
    /// Optional scale factor.
    public var scale: (x: Double, y: Double, z: Double)?

    public init(uri: String, scale: (x: Double, y: Double, z: Double)? = nil) {
        self.uri = uri
        self.scale = scale
    }

    public static func == (lhs: MeshRef, rhs: MeshRef) -> Bool {
        guard lhs.uri == rhs.uri else { return false }
        switch (lhs.scale, rhs.scale) {
        case (nil, nil): return true
        case let (a?, b?): return a.x == b.x && a.y == b.y && a.z == b.z
        default: return false
        }
    }
}

/// Material description.
public struct Material: Sendable, Equatable {
    public var name: String?
    /// RGBA color, components 0-1.
    public var color: (r: Double, g: Double, b: Double, a: Double)?
    /// Texture filename/URI.
    public var texture: String?

    public init(name: String? = nil, color: (r: Double, g: Double, b: Double, a: Double)? = nil, texture: String? = nil) {
        self.name = name
        self.color = color
        self.texture = texture
    }

    public static func == (lhs: Material, rhs: Material) -> Bool {
        guard lhs.name == rhs.name && lhs.texture == rhs.texture else { return false }
        switch (lhs.color, rhs.color) {
        case (nil, nil): return true
        case let (a?, b?): return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a
        default: return false
        }
    }
}
