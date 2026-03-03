import Foundation
import simd
import URDFKitCore

// MARK: - Scalar One Euro Filter

/// Speed-adaptive low-pass filter for noisy human input signals.
///
/// Based on: Casiez, Roussel & Vogel, "1€ Filter: A Simple Speed-based
/// Low-pass Filter for Noisy Input in Interactive Systems" (CHI 2012).
///
/// - `minCutoff`: minimum cutoff frequency (Hz). Lower = more smoothing when
///   still, but more lag. Good default: 1.0
/// - `beta`: speed coefficient. Higher = less lag when moving fast, but more
///   jitter. Good default: 0.0 (no speed adaptation) to 1.0.
/// - `dcutoff`: cutoff for the derivative (speed) low-pass. Usually 1.0.
public struct OneEuroFilterScalar: Sendable {
    public var minCutoff: Double
    public var beta: Double
    public var dcutoff: Double

    private var xPrev: Double?
    private var dxFiltered: Double = 0
    private var tPrev: Double?

    public init(minCutoff: Double = 1.0, beta: Double = 0.5, dcutoff: Double = 1.0) {
        self.minCutoff = minCutoff
        self.beta = beta
        self.dcutoff = dcutoff
    }

    public mutating func filter(value: Double, timestamp: Double) -> Double {
        guard let xPrev, let tPrev else {
            self.xPrev = value
            self.tPrev = timestamp
            self.dxFiltered = 0
            return value
        }

        let dt = max(timestamp - tPrev, 1e-6)
        self.tPrev = timestamp

        // Estimate derivative
        let dx = (value - xPrev) / dt

        // Low-pass the derivative
        let alphaD = smoothingFactor(cutoff: dcutoff, dt: dt)
        dxFiltered = alphaD * dx + (1 - alphaD) * dxFiltered

        // Adaptive cutoff based on filtered speed
        let cutoff = minCutoff + beta * abs(dxFiltered)

        // Low-pass the signal
        let alpha = smoothingFactor(cutoff: cutoff, dt: dt)
        let filtered = alpha * value + (1 - alpha) * xPrev
        self.xPrev = filtered
        return filtered
    }

    public mutating func reset() {
        xPrev = nil
        dxFiltered = 0
        tPrev = nil
    }

    private func smoothingFactor(cutoff: Double, dt: Double) -> Double {
        let r = 2 * .pi * cutoff * dt
        return r / (r + 1)
    }
}

// MARK: - 3D Position Filter (3× scalar)

public struct OneEuroFilterPosition: Sendable {
    private var filterX: OneEuroFilterScalar
    private var filterY: OneEuroFilterScalar
    private var filterZ: OneEuroFilterScalar

    public init(minCutoff: Double = 1.0, beta: Double = 0.5, dcutoff: Double = 1.0) {
        filterX = OneEuroFilterScalar(minCutoff: minCutoff, beta: beta, dcutoff: dcutoff)
        filterY = OneEuroFilterScalar(minCutoff: minCutoff, beta: beta, dcutoff: dcutoff)
        filterZ = OneEuroFilterScalar(minCutoff: minCutoff, beta: beta, dcutoff: dcutoff)
    }

    public mutating func filter(value: SIMD3<Double>, timestamp: Double) -> SIMD3<Double> {
        SIMD3<Double>(
            filterX.filter(value: value.x, timestamp: timestamp),
            filterY.filter(value: value.y, timestamp: timestamp),
            filterZ.filter(value: value.z, timestamp: timestamp)
        )
    }

    public mutating func reset() {
        filterX.reset()
        filterY.reset()
        filterZ.reset()
    }
}

// MARK: - Quaternion Filter (SLERP-based)

/// One Euro Filter for quaternions using SLERP interpolation.
///
/// Instead of filtering each component independently (which breaks
/// unit-quaternion constraint), we measure angular speed and use that
/// to compute an adaptive SLERP factor.
public struct OneEuroFilterQuaternion: Sendable {
    public var minCutoff: Double
    public var beta: Double
    public var dcutoff: Double

    private var qPrev: simd_quatd?
    private var speedFiltered: Double = 0
    private var tPrev: Double?

    public init(minCutoff: Double = 1.0, beta: Double = 0.5, dcutoff: Double = 1.0) {
        self.minCutoff = minCutoff
        self.beta = beta
        self.dcutoff = dcutoff
    }

    public mutating func filter(value: simd_quatd, timestamp: Double) -> simd_quatd {
        let q = ensureShortPath(value)

        guard let qPrev, let tPrev else {
            self.qPrev = q
            self.tPrev = timestamp
            self.speedFiltered = 0
            return q
        }

        let dt = max(timestamp - tPrev, 1e-6)
        self.tPrev = timestamp

        // Angular speed: angle of delta quaternion / dt
        let delta = q * qPrev.inverse
        let dotVal = max(-1.0, min(1.0, delta.real))
        let angle = 2.0 * acos(abs(dotVal))
        let angularSpeed = angle / dt

        // Low-pass the angular speed
        let alphaD = smoothingFactor(cutoff: dcutoff, dt: dt)
        speedFiltered = alphaD * angularSpeed + (1 - alphaD) * speedFiltered

        // Adaptive cutoff
        let cutoff = minCutoff + beta * speedFiltered
        let alpha = smoothingFactor(cutoff: cutoff, dt: dt)

        // SLERP between previous and current, alpha in [0,1]
        let filtered = simd_slerp(qPrev, q, alpha)
        self.qPrev = filtered
        return simd_normalize(filtered)
    }

    public mutating func reset() {
        qPrev = nil
        speedFiltered = 0
        tPrev = nil
    }

    /// Ensure shortest-path interpolation by flipping sign if needed.
    private func ensureShortPath(_ q: simd_quatd) -> simd_quatd {
        guard let prev = qPrev else { return q }
        if simd_dot(prev, q) < 0 {
            return simd_quatd(ix: -q.imag.x, iy: -q.imag.y, iz: -q.imag.z, r: -q.real)
        }
        return q
    }

    private func smoothingFactor(cutoff: Double, dt: Double) -> Double {
        let r = 2 * .pi * cutoff * dt
        return r / (r + 1)
    }
}

// MARK: - Combined Pose Filter

/// Filters a full 6-DoF pose (position + orientation) using One Euro Filters.
public struct OneEuroFilterPose: Sendable {
    public var positionFilter: OneEuroFilterPosition
    public var orientationFilter: OneEuroFilterQuaternion

    public init(
        minCutoff: Double = 1.0,
        beta: Double = 0.5,
        dcutoff: Double = 1.0
    ) {
        positionFilter = OneEuroFilterPosition(minCutoff: minCutoff, beta: beta, dcutoff: dcutoff)
        orientationFilter = OneEuroFilterQuaternion(minCutoff: minCutoff, beta: beta, dcutoff: dcutoff)
    }

    public mutating func filter(pose: Transform3D, timestamp: Double) -> Transform3D {
        let filteredPosition = positionFilter.filter(value: pose.translation, timestamp: timestamp)
        let filteredRotation = orientationFilter.filter(value: pose.rotation, timestamp: timestamp)
        return Transform3D(translation: filteredPosition, rotation: filteredRotation)
    }

    public mutating func reset() {
        positionFilter.reset()
        orientationFilter.reset()
    }
}
