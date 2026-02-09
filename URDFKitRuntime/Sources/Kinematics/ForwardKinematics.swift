import Foundation
import URDFKitCore

/// Computes forward kinematics for a robot model.
///
/// Given joint positions, produces the world-frame pose of each link.
public struct ForwardKinematics: Sendable {
    public let compiled: CompiledKinematics

    public init(robot: RobotModel) throws {
        self.compiled = try CompiledKinematics(robot: robot)
    }

    /// Compute the world-frame pose of every link.
    ///
    /// - Parameter jointPositionsByID: Full joint position map (including mimic joints).
    /// - Returns: Map from link ID → world-frame Transform3D.
    public func linkPoses(jointPositionsByID: [Joint.ID: Double]) throws -> [Link.ID: Transform3D] {
        try compiled.linkPosesByID(jointPositionsByID: jointPositionsByID)
    }

    /// Compute poses in `compiled.linkIDs` order.
    public func linkPosesArray(jointPositions: [Double]) throws -> [Transform3D] {
        try compiled.linkPoses(jointPositions: jointPositions)
    }
}
