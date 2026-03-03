import Foundation
import URDFKitCore

public enum IKError: Error, Sendable, CustomStringConvertible {
    case unknownRootLink(LinkID)
    case unknownEndEffectorLink(LinkID)
    case endEffectorNotDescendant(root: LinkID, endEffector: LinkID)
    case noActiveJointsFound
    case activeJointNotInChain(JointID)
    case invalidJointVectorLength(expected: Int, actual: Int)

    public var description: String {
        switch self {
        case .unknownRootLink(let id):
            return "IK root link '\(id)' does not exist in the robot model."
        case .unknownEndEffectorLink(let id):
            return "IK end-effector link '\(id)' does not exist in the robot model."
        case .endEffectorNotDescendant(let root, let endEffector):
            return "End-effector link '\(endEffector)' is not a descendant of root '\(root)'."
        case .noActiveJointsFound:
            return "IK chain has no active joints."
        case .activeJointNotInChain(let jointID):
            return "Requested active joint '\(jointID)' is not on the kinematic path."
        case .invalidJointVectorLength(let expected, let actual):
            return "Invalid IK joint vector length. Expected \(expected), got \(actual)."
        }
    }
}

public struct IKChain: Sendable {
    public let rootLinkID: LinkID
    public let endEffectorLinkID: LinkID
    public let activeJointIDs: [JointID]
    public let positionLimits: [ClosedRange<Double>?]
    public let velocityLimits: [Double]
    public let accelerationLimits: [Double]

    public init(
        rootLinkID: LinkID,
        endEffectorLinkID: LinkID,
        activeJointIDs: [JointID],
        positionLimits: [ClosedRange<Double>?],
        velocityLimits: [Double],
        accelerationLimits: [Double]
    ) {
        self.rootLinkID = rootLinkID
        self.endEffectorLinkID = endEffectorLinkID
        self.activeJointIDs = activeJointIDs
        self.positionLimits = positionLimits
        self.velocityLimits = velocityLimits
        self.accelerationLimits = accelerationLimits
    }

    public var dof: Int { activeJointIDs.count }

    public func index(of jointID: JointID) -> Int? {
        activeJointIDs.firstIndex(of: jointID)
    }

    public func makeJointMap(from q: [Double]) throws -> [JointID: Double] {
        guard q.count == dof else {
            throw IKError.invalidJointVectorLength(expected: dof, actual: q.count)
        }

        var result: [JointID: Double] = [:]
        result.reserveCapacity(dof)
        for (i, jointID) in activeJointIDs.enumerated() {
            result[jointID] = q[i]
        }
        return result
    }

    public func makeJointVector(from positions: [JointID: Double]) -> [Double] {
        activeJointIDs.map { positions[$0] ?? 0.0 }
    }
}

public struct IKTarget: Sendable {
    public var pose: Transform3D
    public var positionWeight: Double
    public var orientationWeight: Double

    public init(
        pose: Transform3D,
        positionWeight: Double = 1.0,
        orientationWeight: Double = 1.0
    ) {
        self.pose = pose
        self.positionWeight = positionWeight
        self.orientationWeight = orientationWeight
    }
}

public struct IKSolverOptions: Sendable {
    public var maxIterationsPerFrame: Int
    public var minimumIterationsPerFrame: Int
    public var damping: Double
    public var maxDamping: Double
    public var positionToleranceMeters: Double
    public var orientationToleranceRadians: Double
    public var positionWeight: Double
    public var orientationWeight: Double
    public var cpuBudgetMilliseconds: Double
    public var defaultJointVelocityLimit: Double
    public var defaultJointAccelerationLimit: Double

    public init(
        maxIterationsPerFrame: Int = 4,
        minimumIterationsPerFrame: Int = 2,
        damping: Double = 1e-3,
        maxDamping: Double = 1e-2,
        positionToleranceMeters: Double = 0.005,
        orientationToleranceRadians: Double = 0.05,
        positionWeight: Double = 1.0,
        orientationWeight: Double = 0.35,
        cpuBudgetMilliseconds: Double = 2.5,
        defaultJointVelocityLimit: Double = 6.0,
        defaultJointAccelerationLimit: Double = 24.0
    ) {
        self.maxIterationsPerFrame = maxIterationsPerFrame
        self.minimumIterationsPerFrame = minimumIterationsPerFrame
        self.damping = damping
        self.maxDamping = maxDamping
        self.positionToleranceMeters = positionToleranceMeters
        self.orientationToleranceRadians = orientationToleranceRadians
        self.positionWeight = positionWeight
        self.orientationWeight = orientationWeight
        self.cpuBudgetMilliseconds = cpuBudgetMilliseconds
        self.defaultJointVelocityLimit = defaultJointVelocityLimit
        self.defaultJointAccelerationLimit = defaultJointAccelerationLimit
    }

    public static var visionOSRealtime: IKSolverOptions {
        IKSolverOptions()
    }
}

public struct IKSolveMetrics: Sendable {
    public var solveTimeMilliseconds: Double
    public var iterations: Int
    public var positionErrorMeters: Double
    public var orientationErrorRadians: Double
    public var converged: Bool
    public var degraded: Bool

    public init(
        solveTimeMilliseconds: Double = 0,
        iterations: Int = 0,
        positionErrorMeters: Double = 0,
        orientationErrorRadians: Double = 0,
        converged: Bool = false,
        degraded: Bool = false
    ) {
        self.solveTimeMilliseconds = solveTimeMilliseconds
        self.iterations = iterations
        self.positionErrorMeters = positionErrorMeters
        self.orientationErrorRadians = orientationErrorRadians
        self.converged = converged
        self.degraded = degraded
    }

    public static let zero = IKSolveMetrics()
}

public struct IKStepResult: Sendable {
    public var nextQ: [Double]
    public var metrics: IKSolveMetrics

    public init(nextQ: [Double], metrics: IKSolveMetrics) {
        self.nextQ = nextQ
        self.metrics = metrics
    }
}

public protocol RealtimeIKSolver: AnyObject, Sendable {
    var chain: IKChain { get }
    var options: IKSolverOptions { get set }
    var lastMetrics: IKSolveMetrics { get }
    func reset(currentQ: [Double])
    func solveStep(currentQ: [Double], target: IKTarget, dt: Double) throws -> IKStepResult
}
