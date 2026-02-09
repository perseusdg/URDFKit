import Foundation
import simd
import URDFKitCore

public enum KinematicsError: Error, Sendable, CustomStringConvertible {
    case invalidGraph(String)
    case invalidJointPositionsCount(expected: Int, actual: Int)

    public var description: String {
        switch self {
        case .invalidGraph(let message):
            return "Invalid robot kinematic graph: \(message)"
        case .invalidJointPositionsCount(let expected, let actual):
            return "Invalid joint position vector length: expected \(expected), got \(actual)"
        }
    }
}

/// Precompiled, linearized kinematic structure (parents before children).
public struct CompiledKinematics: Sendable {
    public let linkIDs: [LinkID]
    public let jointIDs: [JointID]
    public let linkIndexByID: [LinkID: Int]
    public let jointIndexByID: [JointID: Int]
    public let rootLinkIndex: Int

    public let parentLinkIndexForJoint: [Int]
    public let childLinkIndexForJoint: [Int]
    public let jointType: [JointType]
    public let jointOrigin: [Transform3D]
    public let axisRaw: [SIMD3<Double>]
    public let axisUnit: [SIMD3<Double>]
    public let traversalJointOrder: [Int]

    public init(robot: RobotModel) throws {
        let modelIndex = robot.makeIndex()

        guard modelIndex.linkByID[robot.rootLink] != nil else {
            throw KinematicsError.invalidGraph("Root link '\(robot.rootLink)' not found in robot.links.")
        }

        // Validate that each child link has at most one parent joint.
        var parentJointByChild: [LinkID: JointID] = [:]
        parentJointByChild.reserveCapacity(robot.links.count)

        for joint in robot.joints {
            if modelIndex.linkByID[joint.parentLink] == nil {
                throw KinematicsError.invalidGraph("Joint '\(joint.id)' references unknown parent link '\(joint.parentLink)'.")
            }
            if modelIndex.linkByID[joint.childLink] == nil {
                throw KinematicsError.invalidGraph("Joint '\(joint.id)' references unknown child link '\(joint.childLink)'.")
            }

            if joint.childLink == robot.rootLink {
                throw KinematicsError.invalidGraph("Root link '\(robot.rootLink)' cannot be a joint child ('\(joint.id)').")
            }

            if let existing = parentJointByChild[joint.childLink] {
                throw KinematicsError.invalidGraph(
                    "Link '\(joint.childLink)' has multiple parent joints ('\(existing)' and '\(joint.id)')."
                )
            }
            parentJointByChild[joint.childLink] = joint.id
        }

        // BFS from root to produce deterministic parent-before-child order.
        var visitedLinks = Set<LinkID>()
        visitedLinks.reserveCapacity(robot.links.count)

        var linkOrder: [LinkID] = []
        linkOrder.reserveCapacity(robot.links.count)

        var jointOrder: [Joint] = []
        jointOrder.reserveCapacity(robot.joints.count)

        var queue: [LinkID] = []
        queue.reserveCapacity(robot.links.count)

        visitedLinks.insert(robot.rootLink)
        linkOrder.append(robot.rootLink)
        queue.append(robot.rootLink)

        var cursor = 0
        while cursor < queue.count {
            let parentLink = queue[cursor]
            cursor += 1

            let childJoints = (modelIndex.childJointsByParent[parentLink] ?? [])
                .sorted(by: { $0.id.rawValue < $1.id.rawValue })

            for joint in childJoints {
                jointOrder.append(joint)

                if visitedLinks.insert(joint.childLink).inserted {
                    linkOrder.append(joint.childLink)
                    queue.append(joint.childLink)
                }
            }
        }

        if visitedLinks.count != robot.links.count {
            let allIDs = Set(robot.links.map(\.id))
            let unreachable = allIDs.subtracting(visitedLinks).map(\.rawValue).sorted()
            throw KinematicsError.invalidGraph("Robot contains disconnected links: \(unreachable.joined(separator: ", ")).")
        }

        if jointOrder.count != robot.joints.count {
            let visitedJointIDs = Set(jointOrder.map(\.id))
            let unreachable = robot.joints.map(\.id).filter { !visitedJointIDs.contains($0) }.map(\.rawValue).sorted()
            throw KinematicsError.invalidGraph("Robot contains disconnected joints: \(unreachable.joined(separator: ", ")).")
        }

        if parentJointByChild.count != robot.links.count - 1 {
            throw KinematicsError.invalidGraph("Expected exactly one parent joint per non-root link.")
        }

        self.rootLinkIndex = 0
        self.linkIDs = linkOrder
        self.linkIndexByID = Dictionary(uniqueKeysWithValues: linkOrder.enumerated().map { ($0.element, $0.offset) })

        self.jointIDs = jointOrder.map(\.id)
        self.jointIndexByID = Dictionary(uniqueKeysWithValues: jointIDs.enumerated().map { ($0.element, $0.offset) })

        var parentIndices: [Int] = []
        var childIndices: [Int] = []
        var types: [JointType] = []
        var origins: [Transform3D] = []
        var rawAxes: [SIMD3<Double>] = []
        var unitAxes: [SIMD3<Double>] = []

        parentIndices.reserveCapacity(jointOrder.count)
        childIndices.reserveCapacity(jointOrder.count)
        types.reserveCapacity(jointOrder.count)
        origins.reserveCapacity(jointOrder.count)
        rawAxes.reserveCapacity(jointOrder.count)
        unitAxes.reserveCapacity(jointOrder.count)

        for joint in jointOrder {
            guard let p = linkIndexByID[joint.parentLink], let c = linkIndexByID[joint.childLink] else {
                throw KinematicsError.invalidGraph("Internal index build failed for joint '\(joint.id)'.")
            }
            parentIndices.append(p)
            childIndices.append(c)
            types.append(joint.type)

            if let origin = joint.origin {
                origins.append(transformFromOrigin(xyz: origin.xyz, rpy: origin.rpy))
            } else {
                origins.append(.identity)
            }

            let rawAxis = joint.axis.vector
            rawAxes.append(rawAxis)

            if simd_length_squared(rawAxis) > 0 {
                unitAxes.append(simd_normalize(rawAxis))
            } else {
                unitAxes.append(Axis.defaultAxis.vector)
            }
        }

        self.parentLinkIndexForJoint = parentIndices
        self.childLinkIndexForJoint = childIndices
        self.jointType = types
        self.jointOrigin = origins
        self.axisRaw = rawAxes
        self.axisUnit = unitAxes
        self.traversalJointOrder = Array(0..<jointOrder.count)
    }

    public func packJointPositions(_ jointPositionsByID: [JointID: Double]) -> [Double] {
        var q = Array(repeating: 0.0, count: jointIDs.count)
        for (id, value) in jointPositionsByID {
            if let i = jointIndexByID[id] {
                q[i] = value
            }
        }
        return q
    }

    /// Returns link poses in `linkIDs` order.
    public func linkPoses(jointPositions: [Double]) throws -> [Transform3D] {
        guard jointPositions.count == jointIDs.count else {
            throw KinematicsError.invalidJointPositionsCount(expected: jointIDs.count, actual: jointPositions.count)
        }

        var poses = Array(repeating: Transform3D.identity, count: linkIDs.count)
        poses[rootLinkIndex] = .identity

        for j in traversalJointOrder {
            let parentIndex = parentLinkIndexForJoint[j]
            let childIndex = childLinkIndexForJoint[j]

            let parentPose = poses[parentIndex]
            let origin = jointOrigin[j]

            let motion = jointMotionTransform(
                type: jointType[j],
                position: jointPositions[j],
                rawAxis: axisRaw[j],
                unitAxis: axisUnit[j]
            )

            poses[childIndex] = parentPose
                .composed(with: origin)
                .composed(with: motion)
        }

        return poses
    }

    public func linkPosesByID(jointPositionsByID: [JointID: Double]) throws -> [LinkID: Transform3D] {
        let q = packJointPositions(jointPositionsByID)
        let poses = try linkPoses(jointPositions: q)
        var dict: [LinkID: Transform3D] = [:]
        dict.reserveCapacity(linkIDs.count)
        for (i, id) in linkIDs.enumerated() {
            dict[id] = poses[i]
        }
        return dict
    }

    private func jointMotionTransform(
        type: JointType,
        position: Double,
        rawAxis: SIMD3<Double>,
        unitAxis: SIMD3<Double>
    ) -> Transform3D {
        switch type {
        case .revolute, .continuous:
            return Transform3D(translation: .zero, rotation: simd_quatd(angle: position, axis: unitAxis))
        case .prismatic:
            return Transform3D(translation: rawAxis * position, rotation: .init(ix: 0, iy: 0, iz: 0, r: 1))
        case .fixed:
            return .identity
        case .floating, .planar:
            return .identity
        }
    }
}
