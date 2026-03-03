import SwiftUI
import URDFKitRealityKit

/// View showing joint sliders for independent joints and read-only mimic values.
struct JointControlsView: View {
    @Bindable var viewModel: RobotViewModel

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 12) {
                if let runtime = viewModel.runtime {
                    Section {
                        Toggle(
                            "Enable Realtime IK",
                            isOn: Binding(
                                get: { viewModel.ikEnabled },
                                set: { enabled in
                                    if enabled {
                                        viewModel.enableIK()
                                    } else {
                                        viewModel.disableIK()
                                    }
                                }
                            )
                        )

                        if viewModel.ikEnabled {
                            VStack(alignment: .leading, spacing: 4) {
                                Text("Backend: \(viewModel.ikBackendLabel)")
                                    .font(.caption)
                                    .foregroundStyle(.secondary)
                                Text(
                                    String(
                                        format: "FPS: %.1f  Solve: %.2f ms  Iter: %d",
                                        viewModel.ikFPS,
                                        viewModel.ikMetrics.solveTimeMilliseconds,
                                        viewModel.ikMetrics.iterations
                                    )
                                )
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(.secondary)
                                Text(
                                    String(
                                        format: "Error: %.1f mm  %.2f°%@",
                                        viewModel.ikMetrics.positionErrorMeters * 1000.0,
                                        viewModel.ikMetrics.orientationErrorRadians * 180.0 / .pi,
                                        viewModel.ikMetrics.degraded ? "  (degraded mode)" : ""
                                    )
                                )
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(viewModel.ikMetrics.converged ? Color.secondary : Color.orange)
                                Text("IK controls: drag = XY, pinch = depth, rotate = yaw")
                                    .font(.caption2)
                                    .foregroundStyle(.tertiary)
                            }
                            .padding(.top, 4)
                        }
                    } header: {
                        Text("Realtime IK")
                            .font(.headline)
                    }

                    // Independent joint sliders
                    Section {
                        ForEach(runtime.independentJoints(), id: \.id) { joint in
                            JointSliderRow(
                                joint: joint,
                                value: Binding(
                                    get: { viewModel.jointValues[joint.id] ?? 0 },
                                    set: { viewModel.setJointValue(joint.id, value: $0) }
                                )
                            )
                        }
                    } header: {
                        Text("Independent Joints")
                            .font(.headline)
                    }
                    .disabled(viewModel.ikEnabled)

                    // Mimic joints (read-only)
                    if !viewModel.mimicValues.isEmpty {
                        Section {
                            ForEach(runtime.mimicJoints(), id: \.id) { joint in
                                MimicJointRow(
                                    joint: joint,
                                    value: viewModel.mimicValues[joint.id] ?? 0
                                )
                            }
                        } header: {
                            Text("Mimic Joints (read-only)")
                                .font(.headline)
                        }
                    }
                } else {
                    Text("No robot loaded")
                        .foregroundStyle(.secondary)
                }
            }
            .padding()
        }
    }
}

struct JointSliderRow: View {
    let joint: Joint
    @Binding var value: Double

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack {
                Text(joint.name)
                    .font(.subheadline.bold())
                Spacer()
                Text(String(format: "%.3f", value))
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(.secondary)
            }
            Slider(
                value: $value,
                in: sliderRange,
                step: 0.01
            )
        }
    }

    private var sliderRange: ClosedRange<Double> {
        if let limit = joint.limit {
            return limit.lower...limit.upper
        }
        // continuous or no limits
        return (-Double.pi)...Double.pi
    }
}

struct MimicJointRow: View {
    let joint: Joint
    let value: Double

    var body: some View {
        HStack {
            Text(joint.name)
                .font(.subheadline)
            Spacer()
            Text(String(format: "%.3f", value))
                .font(.caption.monospacedDigit())
                .foregroundStyle(.secondary)
            if let mimic = joint.mimic {
                Text("→ \(mimic.jointName.rawValue)")
                    .font(.caption2)
                    .foregroundStyle(.tertiary)
            }
        }
    }
}
