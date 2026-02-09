import Foundation

/// A single link in the robot kinematic tree.
public struct Link: Sendable, Equatable, Identifiable {
    public typealias ID = LinkID

    /// Unique identifier (same as `name` in URDF).
    public var id: ID
    /// Link name from URDF.
    public var name: String {
        get { id.rawValue }
        set { id = LinkID(rawValue: newValue) }
    }
    /// Visual geometries attached to this link.
    public var visuals: [Visual]
    /// Collision geometries (deferred, but placeholder).
    public var collisions: [Collision]

    public init(name: String, visuals: [Visual] = [], collisions: [Collision] = []) {
        self.id = LinkID(rawValue: name)
        self.visuals = visuals
        self.collisions = collisions
    }

    public init(id: ID, visuals: [Visual] = [], collisions: [Collision] = []) {
        self.id = id
        self.visuals = visuals
        self.collisions = collisions
    }
}

/// A visual element on a link.
public struct Visual: Sendable, Equatable {
    /// Optional name for this visual.
    public var name: String?
    /// Transform from the link frame to this visual's geometry.
    public var origin: Origin?
    /// The geometry shape.
    public var geometry: Geometry
    /// Optional material.
    public var material: Material?

    public init(name: String? = nil, origin: Origin? = nil, geometry: Geometry, material: Material? = nil) {
        self.name = name
        self.origin = origin
        self.geometry = geometry
        self.material = material
    }
}

/// A collision element on a link (same structure as Visual, without material).
public struct Collision: Sendable, Equatable {
    public var name: String?
    public var origin: Origin?
    public var geometry: Geometry

    public init(name: String? = nil, origin: Origin? = nil, geometry: Geometry) {
        self.name = name
        self.origin = origin
        self.geometry = geometry
    }
}
