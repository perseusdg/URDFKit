import Foundation
import URDFKitCore
import URDFKitRuntime

/// The UI-free "brain" that holds the robot state.
///
/// Owns the model, resolver, kinematics, and mesh loader.
/// SampleApp uses this to drive rendering.
public final class RobotRuntime: @unchecked Sendable {
    public let robot: RobotModel
    public let modelIndex: RobotModelIndex
    public let assetResolver: AssetResolver
    public let mimicResolver: MimicResolver
    public let forwardKinematics: ForwardKinematics
    public let meshLoader: MeshLoader
    public let jointIndex: JointIndex
    private let cachedSceneDescription: RobotSceneDescription

    private var independentPositions: [Joint.ID: Double]
    private let lock = NSLock()

    public init(
        robot: RobotModel,
        assetResolver: AssetResolver,
        meshLoader: MeshLoader
    ) throws {
        self.robot = robot
        self.modelIndex = robot.makeIndex()
        self.assetResolver = assetResolver
        self.jointIndex = JointIndex(robot: robot)
        self.mimicResolver = MimicResolver(jointIndex: jointIndex)
        self.forwardKinematics = try ForwardKinematics(robot: robot)
        self.meshLoader = meshLoader
        self.cachedSceneDescription = buildSceneDescription(from: robot, index: modelIndex)

        // Initialize all independent joints to 0
        var initial: [Joint.ID: Double] = [:]
        for jointID in jointIndex.independent {
            initial[jointID] = 0.0
        }
        self.independentPositions = initial
    }

    /// Set the position of an independent joint.
    public func setIndependentJoint(_ id: Joint.ID, value: Double) {
        lock.lock()
        defer { lock.unlock() }
        if jointIndex.independent.contains(id) {
            independentPositions[id] = value
        }
    }

    /// Set multiple independent joints atomically.
    public func setIndependentJoints(_ values: [Joint.ID: Double]) {
        lock.lock()
        defer { lock.unlock() }
        for (jointID, value) in values where jointIndex.independent.contains(jointID) {
            independentPositions[jointID] = value
        }
    }

    /// Get current independent joint positions (copy).
    public func currentIndependentPositions() -> [Joint.ID: Double] {
        lock.lock()
        defer { lock.unlock() }
        return independentPositions
    }

    /// Get independent joint positions in IK chain order.
    public func currentIndependentJointVector(for chain: IKChain) -> [Double] {
        lock.lock()
        defer { lock.unlock() }
        return chain.activeJointIDs.map { independentPositions[$0] ?? 0.0 }
    }

    /// Get the full (expanded) joint positions, including mimic joints.
    public func currentFullJointPositions() throws -> [Joint.ID: Double] {
        let indep: [Joint.ID: Double]
        lock.lock()
        indep = independentPositions
        lock.unlock()
        return try mimicResolver.expand(independent: indep)
    }

    /// Compute current link poses from current joint state.
    public func currentLinkPoses() throws -> [Link.ID: Transform3D] {
        let full = try currentFullJointPositions()
        return try forwardKinematics.linkPoses(jointPositionsByID: full)
    }

    /// Build the scene description for the robot.
    public func sceneDescription() -> RobotSceneDescription {
        cachedSceneDescription
    }

    /// Get joint info for UI purposes.
    public func independentJoints() -> [Joint] {
        robot.joints.filter { jointIndex.independent.contains($0.id) }
    }

    /// Get mimic joints for display.
    public func mimicJoints() -> [Joint] {
        robot.joints.filter { jointIndex.mimicDependencies[$0.id] != nil }
    }
}
