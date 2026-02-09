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

    public init() {}

    /// Load a URDF from a URL.
    public func loadURDF(url: URL, packageMap: [String: URL] = [:]) {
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
        } catch {
            self.errorMessage = error.localizedDescription
            self.runtime = nil
        }
    }

    /// Load the bundled sample URDF.
    public func loadBundledSample() {
        guard let url = Bundle.main.url(forResource: "sample_robot", withExtension: "urdf") else {
            errorMessage = "Bundled sample URDF not found"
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
}
