import SwiftUI

@main
struct URDFKitSample_iOSApp: App {
    @State private var viewModel = RobotViewModel()

    var body: some Scene {
        WindowGroup {
            NavigationSplitView {
                VStack(spacing: 16) {
                    RobotDocumentPicker(viewModel: viewModel)
                        .padding()

                    Divider()

                    RendererToggle(useDebugRenderer: $viewModel.useDebugRenderer)

                    Divider()

                    JointControlsView(viewModel: viewModel)
                }
                .navigationTitle("URDFKit")
            } detail: {
                if viewModel.isLoaded {
                    RobotRealityView(viewModel: viewModel)
                } else {
                    ContentUnavailableView(
                        "No Robot Loaded",
                        systemImage: "cube.transparent",
                        description: Text("Load a URDF file or use the bundled sample.")
                    )
                }
            }
        }
    }
}
