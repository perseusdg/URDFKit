import Foundation
import URDFKitCore

public enum IKChainBuilder {
    public static func makeChain(
        robot: RobotModel,
        rootLinkID: LinkID,
        endEffectorLinkID: LinkID,
        preferredActiveJointIDs: [JointID]? = nil,
        options: IKSolverOptions = .visionOSRealtime
    ) throws -> IKChain {
        let index = robot.makeIndex()

        guard index.linkByID[rootLinkID] != nil else {
            throw IKError.unknownRootLink(rootLinkID)
        }
        guard index.linkByID[endEffectorLinkID] != nil else {
            throw IKError.unknownEndEffectorLink(endEffectorLinkID)
        }

        let jointIndex = JointIndex(robot: robot)

        var pathJointsReversed: [Joint] = []
        var cursor = endEffectorLinkID
        var reachedRoot = false

        while cursor != rootLinkID {
            guard let parentJoint = index.parentJointByChild[cursor] else {
                break
            }
            pathJointsReversed.append(parentJoint)
            cursor = parentJoint.parentLink
            if cursor == rootLinkID {
                reachedRoot = true
            }
        }

        guard reachedRoot || endEffectorLinkID == rootLinkID else {
            throw IKError.endEffectorNotDescendant(root: rootLinkID, endEffector: endEffectorLinkID)
        }

        let pathJoints = pathJointsReversed.reversed()

        func isMovable(_ joint: Joint) -> Bool {
            switch joint.type {
            case .revolute, .continuous, .prismatic:
                return true
            case .fixed, .floating, .planar:
                return false
            }
        }

        let candidateJoints = pathJoints.filter { joint in
            isMovable(joint) && jointIndex.mimicDependencies[joint.id] == nil
        }

        let activeJoints: [Joint]
        if let preferred = preferredActiveJointIDs {
            let preferredSet = Set(preferred)
            activeJoints = candidateJoints.filter { preferredSet.contains($0.id) }
            if activeJoints.count != preferredSet.count {
                let activeIDs = Set(activeJoints.map(\.id))
                if let missing = preferred.first(where: { !activeIDs.contains($0) }) {
                    throw IKError.activeJointNotInChain(missing)
                }
            }
        } else {
            activeJoints = candidateJoints
        }

        guard !activeJoints.isEmpty else {
            throw IKError.noActiveJointsFound
        }

        var limits: [ClosedRange<Double>?] = []
        limits.reserveCapacity(activeJoints.count)

        var velocities: [Double] = []
        velocities.reserveCapacity(activeJoints.count)

        var accelerations: [Double] = []
        accelerations.reserveCapacity(activeJoints.count)

        for joint in activeJoints {
            switch joint.type {
            case .continuous:
                limits.append(nil)
            case .revolute, .prismatic:
                if let limit = joint.limit {
                    limits.append(limit.lower...limit.upper)
                } else {
                    limits.append(nil)
                }
            case .fixed, .floating, .planar:
                limits.append(nil)
            }

            let vLimit = (joint.limit?.velocity ?? 0) > 0
                ? (joint.limit?.velocity ?? options.defaultJointVelocityLimit)
                : options.defaultJointVelocityLimit
            velocities.append(vLimit)

            let aLimit = max(options.defaultJointAccelerationLimit, vLimit * 4.0)
            accelerations.append(aLimit)
        }

        return IKChain(
            rootLinkID: rootLinkID,
            endEffectorLinkID: endEffectorLinkID,
            activeJointIDs: activeJoints.map(\.id),
            positionLimits: limits,
            velocityLimits: velocities,
            accelerationLimits: accelerations
        )
    }
}
