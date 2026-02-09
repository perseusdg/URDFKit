/// Precomputed indices for fast lookups on a `RobotModel`.
public struct RobotModelIndex: Sendable {
    public let linkByID: [Link.ID: Link]
    public let jointByID: [Joint.ID: Joint]
    public let childJointsByParent: [Link.ID: [Joint]]
    public let parentJointByChild: [Link.ID: Joint]

    public init(robot: RobotModel) {
        self.linkByID = Dictionary(uniqueKeysWithValues: robot.links.map { ($0.id, $0) })
        self.jointByID = Dictionary(uniqueKeysWithValues: robot.joints.map { ($0.id, $0) })

        var childMap: [Link.ID: [Joint]] = [:]
        childMap.reserveCapacity(robot.links.count)

        var parentMap: [Link.ID: Joint] = [:]
        parentMap.reserveCapacity(robot.links.count)

        for joint in robot.joints {
            childMap[joint.parentLink, default: []].append(joint)
            parentMap[joint.childLink] = joint
        }

        self.childJointsByParent = childMap
        self.parentJointByChild = parentMap
    }
}

public extension RobotModel {
    /// Build a reusable index for fast lookups (links/joints/adjacency).
    func makeIndex() -> RobotModelIndex {
        RobotModelIndex(robot: self)
    }
}
