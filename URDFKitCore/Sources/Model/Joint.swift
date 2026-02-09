import Foundation

/// A joint connecting two links.
public struct Joint: Sendable, Equatable, Identifiable {
    public typealias ID = JointID

    /// Unique identifier (same as `name` in URDF).
    public var id: ID
    /// Joint name from URDF.
    public var name: String {
        get { id.rawValue }
        set { id = JointID(rawValue: newValue) }
    }
    /// Type of joint.
    public var type: JointType
    /// Parent link name.
    public var parentLink: Link.ID
    /// Child link name.
    public var childLink: Link.ID
    /// Transform from parent link to joint frame.
    public var origin: Origin?
    /// Joint axis (unit vector in joint frame).
    public var axis: Axis
    /// Joint limits (for revolute and prismatic).
    public var limit: JointLimit?
    /// Mimic specification (this joint mimics another).
    public var mimic: Mimic?

    public init(
        name: String,
        type: JointType,
        parentLink: Link.ID,
        childLink: Link.ID,
        origin: Origin? = nil,
        axis: Axis = .defaultAxis,
        limit: JointLimit? = nil,
        mimic: Mimic? = nil
    ) {
        self.id = JointID(rawValue: name)
        self.type = type
        self.parentLink = parentLink
        self.childLink = childLink
        self.origin = origin
        self.axis = axis
        self.limit = limit
        self.mimic = mimic
    }
}

/// Supported joint types.
public enum JointType: String, Sendable, Equatable {
    case revolute
    case continuous
    case prismatic
    case fixed
    case floating
    case planar
}

/// Axis specification for a joint.
public struct Axis: Sendable, Equatable {
    public var xyz: (x: Double, y: Double, z: Double)

    public init(x: Double, y: Double, z: Double) {
        self.xyz = (x, y, z)
    }

    /// Default axis is along X (URDF default).
    public static let defaultAxis = Axis(x: 1, y: 0, z: 0)

    public static func == (lhs: Axis, rhs: Axis) -> Bool {
        lhs.xyz.x == rhs.xyz.x && lhs.xyz.y == rhs.xyz.y && lhs.xyz.z == rhs.xyz.z
    }
}

/// Joint limits.
public struct JointLimit: Sendable, Equatable {
    public var lower: Double
    public var upper: Double
    public var effort: Double
    public var velocity: Double

    public init(lower: Double = 0, upper: Double = 0, effort: Double = 0, velocity: Double = 0) {
        self.lower = lower
        self.upper = upper
        self.effort = effort
        self.velocity = velocity
    }
}

/// Mimic specification — this joint mimics another joint.
public struct Mimic: Sendable, Equatable {
    /// Name of the joint this one mimics ("driver" joint).
    public var jointName: JointID
    /// Multiplication factor.
    public var multiplier: Double
    /// Offset added after multiplication.
    public var offset: Double

    public init(jointName: JointID, multiplier: Double = 1.0, offset: Double = 0.0) {
        self.jointName = jointName
        self.multiplier = multiplier
        self.offset = offset
    }
}
