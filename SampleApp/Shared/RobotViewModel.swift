import Foundation
import URDFKitRealityKit

/// ViewModel that wraps the RobotRuntime for SwiftUI.
@MainActor
@Observable
public final class RobotViewModel {
    /// The loaded robot runtime, if any.
    public private(set) var runtime: RobotRuntime?
    /// Error message from loading.
    public var errorMessage: String?
    /// Whether the robot is loaded.
    public var isLoaded: Bool { runtime != nil }
    /// Current independent joint values for slider binding.
    public var jointValues: [Joint.ID: Double] = [:]
    /// Current mimic (read-only) joint values.
    public private(set) var mimicValues: [Joint.ID: Double] = [:]
    /// Whether to use the debug box renderer.
    public var useDebugRenderer: Bool = false

    /// Whether realtime IK is enabled.
    public private(set) var ikEnabled: Bool = false
    /// Latest realtime IK metrics.
    public private(set) var ikMetrics: IKSolveMetrics = .zero
    /// Smoothed IK loop FPS.
    public private(set) var ikFPS: Double = 0
    /// Solver backend label for UI.
    public private(set) var ikBackendLabel: String = "Disabled"

    private var ikChain: IKChain?
    private var ikLoop: IKLoopActor?

    public init() {}

    /// Load a URDF from a URL.
    public func loadURDF(url: URL, packageMap: [String: URL] = [:]) {
        disableIK()

        let parser = URDFParser()
        do {
            let robot = try parser.parse(url: url)
            let resolver = AssetResolver(
                baseURL: url.deletingLastPathComponent(),
                packageMap: packageMap
            )
            let importer = ModelIOMeshImporter()
            let loader = MeshLoader(importers: [importer])
            let rt = try RobotRuntime(
                robot: robot,
                assetResolver: resolver,
                meshLoader: loader
            )

            self.runtime = rt
            self.errorMessage = nil

            // Initialize joint values
            jointValues = [:]
            for joint in rt.independentJoints() {
                jointValues[joint.id] = 0.0
            }
            updateMimicValues()

            if rt.modelIndex.linkByID["ee_gripper_link"] != nil {
                enableIK()
            }
        } catch {
            self.errorMessage = error.localizedDescription
            self.runtime = nil
        }
    }

    /// Load the bundled WidowX-AI URDF.
    public func loadBundledSample() {
        guard let url = Bundle.main.url(
            forResource: "wxai_follower",
            withExtension: "urdf",
            subdirectory: "widowx-ai"
        ) else {
            errorMessage = "Bundled WidowX-AI URDF not found"
            return
        }
        loadURDF(url: url)
    }

    /// Update a joint value (called from slider).
    public func setJointValue(_ jointID: Joint.ID, value: Double) {
        jointValues[jointID] = value
        runtime?.setIndependentJoint(jointID, value: value)
        updateMimicValues()
    }

    /// Enable realtime IK for WidowX defaults.
    public func enableIK() {
        guard let runtime else { return }

        do {
            let chain = try IKChainBuilder.makeChain(
                robot: runtime.robot,
                rootLinkID: "base_link",
                endEffectorLinkID: "ee_gripper_link",
                preferredActiveJointIDs: ["joint_0", "joint_1", "joint_2", "joint_3", "joint_4", "joint_5"],
                options: .visionOSRealtime
            )
            let solver = try makeIKSolver(robot: runtime.robot, chain: chain)
            let loop = IKLoopActor(runtime: runtime, chain: chain, solver: solver)

            self.ikChain = chain
            self.ikLoop = loop
            self.ikEnabled = true
            self.ikMetrics = .zero
            self.ikFPS = 0

            Task { [weak self] in
                await loop.start { metrics, fps in
                    guard let self else { return }
                    self.ikMetrics = metrics
                    self.ikFPS = fps
                    self.syncJointValuesFromRuntime()
                }
            }
        } catch {
            self.errorMessage = "Failed to enable IK: \(error)"
            self.ikEnabled = false
            self.ikChain = nil
            self.ikLoop = nil
            self.ikBackendLabel = "Disabled"
        }
    }

    /// Disable realtime IK and stop the solver loop.
    public func disableIK() {
        if let loop = ikLoop {
            Task { await loop.stop() }
        }
        ikLoop = nil
        ikChain = nil
        ikEnabled = false
        ikMetrics = .zero
        ikFPS = 0
        ikBackendLabel = "Disabled"
    }

    /// Push a new target pose to the realtime IK loop.
    public func updateIKTarget(_ target: IKTarget?) {
        guard ikEnabled, let loop = ikLoop else { return }
        Task {
            await loop.updateTarget(target)
        }
    }

    public var ikEndEffectorLinkID: LinkID? {
        ikChain?.endEffectorLinkID
    }

    public func currentEndEffectorPose() -> Transform3D? {
        guard let runtime, let eeID = ikChain?.endEffectorLinkID else { return nil }
        guard let poses = try? runtime.currentLinkPoses() else { return nil }
        return poses[eeID]
    }

    /// Refresh mimic joint display values.
    private func updateMimicValues() {
        guard let runtime else { return }
        if let full = try? runtime.currentFullJointPositions() {
            var newMimic: [Joint.ID: Double] = [:]
            for joint in runtime.mimicJoints() {
                newMimic[joint.id] = full[joint.id] ?? 0
            }
            mimicValues = newMimic
        }
    }

    private func syncJointValuesFromRuntime() {
        guard let runtime else { return }
        let values = runtime.currentIndependentPositions()
        for (jointID, value) in values {
            jointValues[jointID] = value
        }
        updateMimicValues()
    }

    private func makeIKSolver(robot: RobotModel, chain: IKChain) throws -> any RealtimeIKSolver {
        let pinocchio = try PinocchioRealtimeIKSolver(
            robot: robot,
            chain: chain,
            options: .visionOSRealtime
        )
        switch pinocchio.backendMode {
        case .nativePinocchio:
            ikBackendLabel = "Pinocchio (native)"
        case .swiftFallback:
            ikBackendLabel = "Pinocchio (Swift fallback)"
        }
        return pinocchio
    }
}

private actor IKLoopActor {
    typealias MetricsHandler = @MainActor @Sendable (IKSolveMetrics, Double) -> Void

    private let runtime: RobotRuntime
    private let chain: IKChain
    private let solver: any RealtimeIKSolver
    private let targetFrameDurationNanos: UInt64
    private let settleFramesAfterTargetLoss: Int

    private var latestTarget: IKTarget?
    private var lastActiveTarget: IKTarget?
    private var settleFramesRemaining: Int = 0

    private var isRunning = false
    private var loopTask: Task<Void, Never>?
    private var lastTick: ContinuousClock.Instant?
    private var smoothedFPS: Double = 0

    /// One Euro Filter for smoothing noisy gesture-driven IK targets.
    private var poseFilter = OneEuroFilterPose(minCutoff: 1.5, beta: 0.4, dcutoff: 1.0)
    private var filterTimestamp: Double = 0

    init(
        runtime: RobotRuntime,
        chain: IKChain,
        solver: any RealtimeIKSolver,
        targetFPS: Double = 60,
        settleFramesAfterTargetLoss: Int = 8
    ) {
        self.runtime = runtime
        self.chain = chain
        self.solver = solver
        self.targetFrameDurationNanos = UInt64((1.0 / max(1, targetFPS)) * 1_000_000_000.0)
        self.settleFramesAfterTargetLoss = settleFramesAfterTargetLoss
    }

    func start(metricsHandler: @escaping MetricsHandler) {
        guard !isRunning else { return }
        isRunning = true
        loopTask = Task {
            await runLoop(metricsHandler: metricsHandler)
        }
    }

    func stop() {
        isRunning = false
        loopTask?.cancel()
        loopTask = nil
        latestTarget = nil
        lastActiveTarget = nil
        settleFramesRemaining = 0
        lastTick = nil
        smoothedFPS = 0
        poseFilter.reset()
        filterTimestamp = 0
    }

    func updateTarget(_ target: IKTarget?) {
        if target != nil && latestTarget == nil {
            // New gesture starting — reset filter to avoid stale state.
            poseFilter.reset()
            filterTimestamp = 0
        }
        latestTarget = target
        if let target {
            lastActiveTarget = target
            settleFramesRemaining = settleFramesAfterTargetLoss
        }
    }

    private func runLoop(metricsHandler: @escaping MetricsHandler) async {
        while isRunning && !Task.isCancelled {
            let now = ContinuousClock.now
            let dt: Double
            if let lastTick {
                dt = durationSeconds(lastTick.duration(to: now))
            } else {
                dt = 1.0 / 60.0
            }
            self.lastTick = now

            let targetForFrame = latestTarget ?? (settleFramesRemaining > 0 ? lastActiveTarget : nil)
            if latestTarget == nil && settleFramesRemaining > 0 {
                settleFramesRemaining -= 1
            }

            guard let target = targetForFrame else {
                try? await Task.sleep(nanoseconds: targetFrameDurationNanos)
                continue
            }

            // Smooth the target pose through the One Euro Filter to
            // suppress gesture noise before feeding it to the IK solver.
            filterTimestamp += dt
            let filteredPose = poseFilter.filter(pose: target.pose, timestamp: filterTimestamp)
            let filteredTarget = IKTarget(
                pose: filteredPose,
                positionWeight: target.positionWeight,
                orientationWeight: target.orientationWeight
            )

            let currentQ = runtime.currentIndependentJointVector(for: chain)
            do {
                let step = try solver.solveStep(currentQ: currentQ, target: filteredTarget, dt: dt)
                let mapped = try chain.makeJointMap(from: step.nextQ)
                runtime.setIndependentJoints(mapped)
                updateFPS(dt: dt)
                await metricsHandler(step.metrics, smoothedFPS)
            } catch {
                try? await Task.sleep(nanoseconds: targetFrameDurationNanos)
            }
        }
    }

    private func updateFPS(dt: Double) {
        let clampedDt = max(1e-4, dt)
        let instantFPS = 1.0 / clampedDt
        if smoothedFPS <= 0 {
            smoothedFPS = instantFPS
        } else {
            smoothedFPS = (smoothedFPS * 0.85) + (instantFPS * 0.15)
        }
    }

    private func durationSeconds(_ duration: Duration) -> Double {
        let c = duration.components
        return Double(c.seconds) + (Double(c.attoseconds) / 1_000_000_000_000_000_000.0)
    }
}
