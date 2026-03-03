import Foundation
import simd
import URDFKitCore

public final class DampedLeastSquaresIKSolver: RealtimeIKSolver, @unchecked Sendable {
    public let chain: IKChain
    public var options: IKSolverOptions
    public private(set) var lastMetrics: IKSolveMetrics = .zero

    private let compiled: CompiledKinematics
    private let eeLinkIndex: Int
    private let activeToCompiledIndices: [Int]

    private var previousVelocity: [Double]
    private var degradeLevel: Int = 0
    private var underBudgetFrames: Int = 0

    private var fullJointPositions: [Double]
    private var jacobian: [Double]
    private var weightedTask: [Double]
    private var normalMatrix6x6: [Double]
    private var solveVector6: [Double]

    public init(
        robot: RobotModel,
        chain: IKChain,
        options: IKSolverOptions = .visionOSRealtime
    ) throws {
        self.chain = chain
        self.options = options
        self.compiled = try CompiledKinematics(robot: robot)

        guard let eeIndex = compiled.linkIndexByID[chain.endEffectorLinkID] else {
            throw IKError.unknownEndEffectorLink(chain.endEffectorLinkID)
        }
        self.eeLinkIndex = eeIndex

        var map: [Int] = []
        map.reserveCapacity(chain.activeJointIDs.count)
        for jointID in chain.activeJointIDs {
            guard let compiledIndex = compiled.jointIndexByID[jointID] else {
                throw IKError.activeJointNotInChain(jointID)
            }
            map.append(compiledIndex)
        }
        self.activeToCompiledIndices = map

        self.previousVelocity = Array(repeating: 0, count: chain.activeJointIDs.count)
        self.fullJointPositions = Array(repeating: 0, count: compiled.jointIDs.count)
        self.jacobian = Array(repeating: 0, count: max(1, chain.activeJointIDs.count * 6))
        self.weightedTask = Array(repeating: 0, count: 6)
        self.normalMatrix6x6 = Array(repeating: 0, count: 36)
        self.solveVector6 = Array(repeating: 0, count: 6)
    }

    public func reset(currentQ: [Double]) {
        if currentQ.count == chain.dof {
            previousVelocity = Array(repeating: 0, count: chain.dof)
        }
        degradeLevel = 0
        underBudgetFrames = 0
        lastMetrics = .zero
    }

    public func solveStep(currentQ: [Double], target: IKTarget, dt: Double) throws -> IKStepResult {
        guard currentQ.count == chain.dof else {
            throw IKError.invalidJointVectorLength(expected: chain.dof, actual: currentQ.count)
        }

        var q = currentQ
        let dtSafe = max(dt, 1.0 / 240.0)
        let started = ContinuousClock.now

        let maxIterations = max(
            options.minimumIterationsPerFrame,
            options.maxIterationsPerFrame - degradeLevel
        )
        let degradedOrientationWeight = options.orientationWeight * pow(0.5, Double(degradeLevel))
        let damping = min(options.maxDamping, options.damping * pow(2.0, Double(degradeLevel)))

        var iterations = 0
        var bestQ = q
        var bestResidual = Double.greatestFiniteMagnitude
        var positionErrorNorm = Double.greatestFiniteMagnitude
        var orientationErrorNorm = Double.greatestFiniteMagnitude

        for _ in 0..<maxIterations {
            iterations += 1

            buildFullJointVector(fromActiveQ: q)
            let poses = try compiled.linkPoses(jointPositions: fullJointPositions)
            let eePose = poses[eeLinkIndex]

            let positionError = target.pose.translation - eePose.translation
            let orientationError = orientationErrorVector(
                current: eePose.rotation,
                target: target.pose.rotation
            )
            positionErrorNorm = simd_length(positionError)
            orientationErrorNorm = simd_length(orientationError)

            let residual = positionErrorNorm + orientationErrorNorm
            if residual < bestResidual {
                bestResidual = residual
                bestQ = q
            }

            if positionErrorNorm <= options.positionToleranceMeters &&
                orientationErrorNorm <= options.orientationToleranceRadians {
                break
            }

            buildWeightedTaskVector(
                positionError: positionError,
                orientationError: orientationError,
                positionWeight: options.positionWeight * target.positionWeight,
                orientationWeight: degradedOrientationWeight * target.orientationWeight
            )

            buildJacobian(linkPoses: poses, eePose: eePose, positionWeight: options.positionWeight * target.positionWeight, orientationWeight: degradedOrientationWeight * target.orientationWeight)

            guard let deltaQ = dampedLeastSquaresStep(
                jacobian: jacobian,
                rows: 6,
                cols: chain.dof,
                task: weightedTask,
                damping: damping
            ) else {
                q = bestQ
                break
            }

            applyDelta(
                deltaQ: deltaQ,
                to: &q,
                dt: dtSafe
            )
        }

        buildFullJointVector(fromActiveQ: q)
        let finalPoses = try compiled.linkPoses(jointPositions: fullJointPositions)
        let finalPose = finalPoses[eeLinkIndex]
        let finalPosError = target.pose.translation - finalPose.translation
        let finalOriError = orientationErrorVector(current: finalPose.rotation, target: target.pose.rotation)
        positionErrorNorm = simd_length(finalPosError)
        orientationErrorNorm = simd_length(finalOriError)

        let elapsed = started.duration(to: ContinuousClock.now)
        let elapsedMs = durationMilliseconds(elapsed)

        adaptDegradeLevel(solveTimeMilliseconds: elapsedMs)

        let metrics = IKSolveMetrics(
            solveTimeMilliseconds: elapsedMs,
            iterations: iterations,
            positionErrorMeters: positionErrorNorm,
            orientationErrorRadians: orientationErrorNorm,
            converged: positionErrorNorm <= options.positionToleranceMeters &&
                orientationErrorNorm <= options.orientationToleranceRadians,
            degraded: degradeLevel > 0
        )
        lastMetrics = metrics

        return IKStepResult(nextQ: q, metrics: metrics)
    }

    private func adaptDegradeLevel(solveTimeMilliseconds: Double) {
        if solveTimeMilliseconds > options.cpuBudgetMilliseconds {
            degradeLevel = min(2, degradeLevel + 1)
            underBudgetFrames = 0
            return
        }

        if solveTimeMilliseconds < options.cpuBudgetMilliseconds * 0.7 {
            underBudgetFrames += 1
            if underBudgetFrames >= 30 {
                degradeLevel = max(0, degradeLevel - 1)
                underBudgetFrames = 0
            }
        } else {
            underBudgetFrames = 0
        }
    }

    private func buildFullJointVector(fromActiveQ activeQ: [Double]) {
        if fullJointPositions.count != compiled.jointIDs.count {
            fullJointPositions = Array(repeating: 0, count: compiled.jointIDs.count)
        } else {
            fullJointPositions.replaceSubrange(0..<fullJointPositions.count, with: repeatElement(0.0, count: fullJointPositions.count))
        }

        for (activeIndex, compiledIndex) in activeToCompiledIndices.enumerated() {
            fullJointPositions[compiledIndex] = activeQ[activeIndex]
        }
    }

    private func buildWeightedTaskVector(
        positionError: SIMD3<Double>,
        orientationError: SIMD3<Double>,
        positionWeight: Double,
        orientationWeight: Double
    ) {
        weightedTask[0] = positionError.x * positionWeight
        weightedTask[1] = positionError.y * positionWeight
        weightedTask[2] = positionError.z * positionWeight
        weightedTask[3] = orientationError.x * orientationWeight
        weightedTask[4] = orientationError.y * orientationWeight
        weightedTask[5] = orientationError.z * orientationWeight
    }

    private func buildJacobian(
        linkPoses: [Transform3D],
        eePose: Transform3D,
        positionWeight: Double,
        orientationWeight: Double
    ) {
        let cols = chain.dof
        if jacobian.count != cols * 6 {
            jacobian = Array(repeating: 0, count: cols * 6)
        } else {
            jacobian.replaceSubrange(0..<jacobian.count, with: repeatElement(0.0, count: jacobian.count))
        }

        let eePosition = eePose.translation

        for column in 0..<cols {
            let jointIndex = activeToCompiledIndices[column]
            let jointType = compiled.jointType[jointIndex]
            let parentLinkIndex = compiled.parentLinkIndexForJoint[jointIndex]
            let parentPose = linkPoses[parentLinkIndex]
            let jointFrameWorld = parentPose.composed(with: compiled.jointOrigin[jointIndex])
            let jointOrigin = jointFrameWorld.translation

            switch jointType {
            case .revolute, .continuous:
                let axisWorld = jointFrameWorld.rotation.act(compiled.axisUnit[jointIndex])
                let linear = simd_cross(axisWorld, eePosition - jointOrigin)
                setJacobianColumn(
                    column: column,
                    linear: linear * positionWeight,
                    angular: axisWorld * orientationWeight
                )
            case .prismatic:
                let axisWorld = jointFrameWorld.rotation.act(compiled.axisRaw[jointIndex])
                setJacobianColumn(
                    column: column,
                    linear: axisWorld * positionWeight,
                    angular: .zero
                )
            case .fixed, .floating, .planar:
                setJacobianColumn(column: column, linear: .zero, angular: .zero)
            }
        }
    }

    private func setJacobianColumn(column: Int, linear: SIMD3<Double>, angular: SIMD3<Double>) {
        let cols = chain.dof
        jacobian[(0 * cols) + column] = linear.x
        jacobian[(1 * cols) + column] = linear.y
        jacobian[(2 * cols) + column] = linear.z
        jacobian[(3 * cols) + column] = angular.x
        jacobian[(4 * cols) + column] = angular.y
        jacobian[(5 * cols) + column] = angular.z
    }

    private func dampedLeastSquaresStep(
        jacobian: [Double],
        rows: Int,
        cols: Int,
        task: [Double],
        damping: Double
    ) -> [Double]? {
        precondition(rows == 6)

        if normalMatrix6x6.count != rows * rows {
            normalMatrix6x6 = Array(repeating: 0, count: rows * rows)
        } else {
            normalMatrix6x6.replaceSubrange(0..<normalMatrix6x6.count, with: repeatElement(0.0, count: normalMatrix6x6.count))
        }

        if solveVector6.count != rows {
            solveVector6 = Array(repeating: 0, count: rows)
        }
        solveVector6 = task

        // Build J * J^T (the normal matrix, before damping)
        for r in 0..<rows {
            for c in 0..<rows {
                var sum = 0.0
                for k in 0..<cols {
                    sum += jacobian[(r * cols) + k] * jacobian[(c * cols) + k]
                }
                normalMatrix6x6[(r * rows) + c] = sum
            }
        }

        // Adaptive damping: scale λ based on manipulability index
        // w = sqrt(det(J * J^T)). When w is small, we're near a
        // singularity and need more damping to prevent wild joint velocities.
        let manipulability = computeManipulability6x6()
        let adaptiveDamping = adaptDamping(baseDamping: damping, manipulability: manipulability)

        // Add damping to diagonal
        for r in 0..<rows {
            normalMatrix6x6[(r * rows) + r] += adaptiveDamping
        }

        guard gaussianSolve6x6(matrix: &normalMatrix6x6, vector: &solveVector6) else {
            return nil
        }

        var deltaQ = Array(repeating: 0.0, count: cols)
        for c in 0..<cols {
            var sum = 0.0
            for r in 0..<rows {
                sum += jacobian[(r * cols) + c] * solveVector6[r]
            }
            if !sum.isFinite {
                return nil
            }
            deltaQ[c] = sum
        }

        return deltaQ
    }

    private func applyDelta(deltaQ: [Double], to q: inout [Double], dt: Double) {
        for i in 0..<q.count {
            var step = deltaQ[i]

            let maxStep = chain.velocityLimits[i] * dt
            if abs(step) > maxStep {
                step = copysign(maxStep, step)
            }

            let desiredVelocity = step / dt
            let previous = previousVelocity[i]
            let maxDeltaVelocity = chain.accelerationLimits[i] * dt
            var clampedVelocity = desiredVelocity

            if abs(desiredVelocity - previous) > maxDeltaVelocity {
                clampedVelocity = previous + copysign(maxDeltaVelocity, desiredVelocity - previous)
            }

            previousVelocity[i] = clampedVelocity
            var candidate = q[i] + (clampedVelocity * dt)

            if let limit = chain.positionLimits[i] {
                if candidate < limit.lowerBound {
                    candidate = limit.lowerBound
                    previousVelocity[i] = 0
                } else if candidate > limit.upperBound {
                    candidate = limit.upperBound
                    previousVelocity[i] = 0
                }
            }

            if candidate.isFinite {
                q[i] = candidate
            }
        }
    }

    /// Compute manipulability index: w = sqrt(det(J * J^T)).
    /// Uses the normalMatrix6x6 which must already contain J*J^T (before damping).
    /// Returns 0 if the determinant is non-positive or non-finite.
    private func computeManipulability6x6() -> Double {
        // Copy so we don't destroy the normal matrix.
        var m = normalMatrix6x6
        let det = determinant6x6(&m)
        guard det.isFinite && det > 0 else { return 0 }
        return det.squareRoot()
    }

    /// 6×6 determinant via LU decomposition (partial pivoting).
    /// The input array is modified in-place.
    private func determinant6x6(_ m: inout [Double]) -> Double {
        let n = 6
        var sign = 1.0
        for i in 0..<n {
            // Partial pivot
            var pivotRow = i
            var pivotValue = abs(m[(i * n) + i])
            for r in (i + 1)..<n {
                let v = abs(m[(r * n) + i])
                if v > pivotValue {
                    pivotValue = v
                    pivotRow = r
                }
            }
            if pivotValue < 1e-30 { return 0 }
            if pivotRow != i {
                for c in 0..<n {
                    m.swapAt((i * n) + c, (pivotRow * n) + c)
                }
                sign = -sign
            }
            let diag = m[(i * n) + i]
            for r in (i + 1)..<n {
                let factor = m[(r * n) + i] / diag
                for c in (i + 1)..<n {
                    m[(r * n) + c] -= factor * m[(i * n) + c]
                }
            }
        }
        var det = sign
        for i in 0..<n {
            det *= m[(i * n) + i]
        }
        return det
    }

    /// Compute adaptive damping from manipulability.
    ///
    /// When manipulability `w` is high (far from singularity), use the base
    /// damping. As `w` drops toward zero (singularity), ramp damping up
    /// toward `options.maxDamping`.
    ///
    /// Uses Nakamura & Hanafusa's formula:
    ///   λ² = baseDamping                              if w ≥ w_threshold
    ///   λ² = baseDamping + (1 - (w/w_threshold)²) × (maxDamping - baseDamping)   otherwise
    private func adaptDamping(baseDamping: Double, manipulability: Double) -> Double {
        let wThreshold = 0.04
        if manipulability >= wThreshold {
            return baseDamping
        }
        let ratio = manipulability / wThreshold
        let scale = 1.0 - (ratio * ratio)
        return baseDamping + scale * (options.maxDamping - baseDamping)
    }

    private func gaussianSolve6x6(matrix: inout [Double], vector: inout [Double]) -> Bool {
        let n = 6
        for i in 0..<n {
            var pivotRow = i
            var pivotValue = abs(matrix[(i * n) + i])
            for r in (i + 1)..<n {
                let value = abs(matrix[(r * n) + i])
                if value > pivotValue {
                    pivotValue = value
                    pivotRow = r
                }
            }

            if pivotValue < 1e-12 || !pivotValue.isFinite {
                return false
            }

            if pivotRow != i {
                for c in 0..<n {
                    matrix.swapAt((i * n) + c, (pivotRow * n) + c)
                }
                vector.swapAt(i, pivotRow)
            }

            let diagonal = matrix[(i * n) + i]
            for c in i..<n {
                matrix[(i * n) + c] /= diagonal
            }
            vector[i] /= diagonal

            for r in 0..<n where r != i {
                let factor = matrix[(r * n) + i]
                if abs(factor) < 1e-12 {
                    continue
                }
                for c in i..<n {
                    matrix[(r * n) + c] -= factor * matrix[(i * n) + c]
                }
                vector[r] -= factor * vector[i]
            }
        }

        for value in vector where !value.isFinite {
            return false
        }
        return true
    }

    private func durationMilliseconds(_ duration: Duration) -> Double {
        let c = duration.components
        return (Double(c.seconds) * 1_000.0) + (Double(c.attoseconds) / 1_000_000_000_000_000.0)
    }

    private func orientationErrorVector(current: simd_quatd, target: simd_quatd) -> SIMD3<Double> {
        let currentNormalized = simd_normalize(current)
        let targetNormalized = simd_normalize(target)
        var delta = targetNormalized * currentNormalized.inverse
        delta = simd_normalize(delta)

        var angle = 2.0 * acos(max(-1.0, min(1.0, delta.real)))
        var axis = SIMD3<Double>(delta.imag.x, delta.imag.y, delta.imag.z)
        let axisLength = simd_length(axis)

        if axisLength < 1e-9 || !axisLength.isFinite {
            return .zero
        }
        axis /= axisLength

        if angle > .pi {
            angle -= 2.0 * .pi
            axis = -axis
        }

        if !angle.isFinite {
            return .zero
        }
        return axis * angle
    }
}
