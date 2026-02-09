import SwiftUI
import URDFKitRealityKit

/// View showing joint sliders for independent joints and read-only mimic values.
struct JointControlsView: View {
    @Bindable var viewModel: RobotViewModel

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 12) {
                if let runtime = viewModel.runtime {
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
                Text("→ \(mimic.jointName)")
                    .font(.caption2)
                    .foregroundStyle(.tertiary)
            }
        }
    }
}
