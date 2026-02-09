import SwiftUI

@main
struct URDFKitSample_visionOSApp: App {
    @State private var viewModel = RobotViewModel()

    var body: some Scene {
        // Minimal control window
        WindowGroup(id: "controls") {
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
        }
        .defaultSize(width: 400, height: 600)

        // Immersive space (launched by default)
        ImmersiveSpace(id: "robotSpace") {
            if viewModel.isLoaded {
                RobotRealityView(viewModel: viewModel)
            }
        }
        .immersionStyle(selection: .constant(.mixed), in: .mixed)
    }
}
