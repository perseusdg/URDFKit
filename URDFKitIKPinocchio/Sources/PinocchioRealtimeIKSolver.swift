import Foundation
import URDFKitCore
import URDFKitRuntime

public enum PinocchioBackendMode: Sendable {
    case swiftFallback
    case nativePinocchio
}

public struct PinocchioBridgeConfiguration: Sendable {
    public var preferNativePinocchio: Bool

    public init(preferNativePinocchio: Bool = true) {
        self.preferNativePinocchio = preferNativePinocchio
    }

    public static let `default` = PinocchioBridgeConfiguration()
}

public final class PinocchioRealtimeIKSolver: RealtimeIKSolver, @unchecked Sendable {
    public let chain: IKChain
    public var options: IKSolverOptions {
        get { fallback.options }
        set { fallback.options = newValue }
    }
    public var lastMetrics: IKSolveMetrics { fallback.lastMetrics }
    public let backendMode: PinocchioBackendMode

    private let fallback: DampedLeastSquaresIKSolver

    public init(
        robot: RobotModel,
        chain: IKChain,
        options: IKSolverOptions = .visionOSRealtime,
        configuration: PinocchioBridgeConfiguration = .default
    ) throws {
        self.chain = chain
        self.fallback = try DampedLeastSquaresIKSolver(robot: robot, chain: chain, options: options)

        if configuration.preferNativePinocchio && Self.nativePinocchioAvailable {
            self.backendMode = .nativePinocchio
        } else {
            self.backendMode = .swiftFallback
        }
    }

    public func reset(currentQ: [Double]) {
        fallback.reset(currentQ: currentQ)
    }

    public func solveStep(currentQ: [Double], target: IKTarget, dt: Double) throws -> IKStepResult {
        try fallback.solveStep(currentQ: currentQ, target: target, dt: dt)
    }

    public static var nativePinocchioAvailable: Bool {
#if URDFKIT_PINOCCHIO_NATIVE
        return false
#else
        return false
#endif
    }
}
