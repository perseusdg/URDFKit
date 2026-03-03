import SwiftUI

@main
struct URDFKitSample_visionOSApp: App {
    @State private var viewModel = RobotViewModel()
    @State private var immersionStyle: ImmersionStyle = .mixed

    var body: some Scene {
        WindowGroup {
            ControlsView(viewModel: viewModel)
        }
        .defaultSize(width: 400, height: 600)

        ImmersiveSpace(id: "robotSpace") {
            RobotRealityView(
                viewModel: viewModel,
                worldOffset: SIMD3<Float>(0, 0.8, -0.5)
            )
        }
        .immersionStyle(selection: $immersionStyle, in: .mixed)
    }
}

private struct ControlsView: View {
    @Bindable var viewModel: RobotViewModel
    @State private var immersiveSpaceOpen = false
    @Environment(\.openImmersiveSpace) private var openImmersiveSpace
    @Environment(\.dismissImmersiveSpace) private var dismissImmersiveSpace

    var body: some View {
        VStack(spacing: 16) {
            RobotDocumentPicker(viewModel: viewModel)
                .padding()

            Divider()

            RendererToggle(useDebugRenderer: $viewModel.useDebugRenderer)

            Divider()

            JointControlsView(viewModel: viewModel)
        }
        .frame(minWidth: 320, idealWidth: 380, maxWidth: 420)
        .padding()
        .onChange(of: viewModel.isLoaded) { _, isLoaded in
            Task {
                if isLoaded && !immersiveSpaceOpen {
                    let result = await openImmersiveSpace(id: "robotSpace")
                    immersiveSpaceOpen = (result == .opened)
                } else if !isLoaded && immersiveSpaceOpen {
                    await dismissImmersiveSpace()
                    immersiveSpaceOpen = false
                }
            }
        }
    }
}
