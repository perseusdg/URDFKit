import Foundation
import URDFKitCore

/// Index of joint DOFs, separating independent and mimic-dependent joints.
public struct JointIndex: Sendable {
    /// Joint IDs that are independently controllable.
    public let independent: [Joint.ID]
    /// All joint IDs (independent + mimic).
    public let full: [Joint.ID]
    /// Map from mimic joint → its driver joint.
    public let mimicDependencies: [Joint.ID: Joint.ID]
    /// Mimic parameters keyed by mimic joint ID.
    public let mimicParameters: [Joint.ID: Mimic]

    /// Build a joint index from a robot model.
    public init(robot: RobotModel) {
        var indep: [Joint.ID] = []
        var deps: [Joint.ID: Joint.ID] = [:]
        var params: [Joint.ID: Mimic] = [:]

        func jointHasControllableDOF(_ joint: Joint) -> Bool {
            switch joint.type {
            case .revolute, .prismatic:
                if let limit = joint.limit {
                    return abs(limit.upper - limit.lower) > 1e-12
                }
                return true
            case .continuous:
                return true
            case .fixed:
                return false
            case .floating, .planar:
                // Parsed but not implemented (treated as identity in FK), so don't expose as controllable DOF.
                return false
            }
        }

        for joint in robot.joints {
            if let mimic = joint.mimic {
                deps[joint.id] = mimic.jointName
                params[joint.id] = mimic
            } else {
                if jointHasControllableDOF(joint) {
                    indep.append(joint.id)
                }
            }
        }

        self.independent = indep
        self.full = robot.joints.map(\.id)
        self.mimicDependencies = deps
        self.mimicParameters = params
    }
}
