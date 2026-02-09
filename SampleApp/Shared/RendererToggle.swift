import SwiftUI

/// Toggle between RealityKit and SampleBox renderer.
struct RendererToggle: View {
    @Binding var useDebugRenderer: Bool

    var body: some View {
        Toggle(isOn: $useDebugRenderer) {
            HStack {
                Image(systemName: useDebugRenderer ? "cube" : "cube.fill")
                Text(useDebugRenderer ? "Debug Boxes" : "RealityKit")
                    .font(.subheadline)
            }
        }
        .toggleStyle(.switch)
        .padding(.horizontal)
    }
}
