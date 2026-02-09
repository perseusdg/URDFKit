// MARK: - URDFKitCore — Robot data model

/// A complete robot model parsed from a URDF file.
public struct RobotModel: Sendable, Equatable {
    /// All links in the robot.
    public var links: [Link]
    /// All joints in the robot.
    public var joints: [Joint]
    /// The ID of the root link (no parent joint).
    public var rootLink: Link.ID
    /// Robot name from the URDF.
    public var name: String

    public init(name: String, links: [Link], joints: [Joint], rootLink: Link.ID) {
        self.name = name
        self.links = links
        self.joints = joints
        self.rootLink = rootLink
    }

    /// Look up a link by ID.
    public func link(named name: String) -> Link? {
        links.first { $0.name == name }
    }

    /// Look up a joint by ID.
    public func joint(named name: String) -> Joint? {
        joints.first { $0.name == name }
    }

    /// All child joints of a given link.
    public func childJoints(of linkID: Link.ID) -> [Joint] {
        joints.filter { $0.parentLink == linkID }
    }

    /// The parent joint of a given link, if any.
    public func parentJoint(of linkID: Link.ID) -> Joint? {
        joints.first { $0.childLink == linkID }
    }
}
