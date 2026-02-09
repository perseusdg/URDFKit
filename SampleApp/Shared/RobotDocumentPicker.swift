import SwiftUI
import UniformTypeIdentifiers

/// Document picker for importing URDF files.
struct RobotDocumentPicker: View {
    @Bindable var viewModel: RobotViewModel
    @State private var showingFilePicker = false

    var body: some View {
        VStack(spacing: 12) {
            Button("Load Bundled Sample") {
                viewModel.loadBundledSample()
            }

            Button("Import URDF from Files…") {
                showingFilePicker = true
            }

            if let error = viewModel.errorMessage {
                Text(error)
                    .font(.caption)
                    .foregroundStyle(.red)
            }
        }
        .fileImporter(
            isPresented: $showingFilePicker,
            allowedContentTypes: [.xml, UTType(filenameExtension: "urdf") ?? .xml],
            allowsMultipleSelection: false
        ) { result in
            switch result {
            case .success(let urls):
                guard let url = urls.first else { return }
                let didStartAccessing = url.startAccessingSecurityScopedResource()
                if didStartAccessing {
                    defer { url.stopAccessingSecurityScopedResource() }
                }
                viewModel.loadURDF(url: url)
            case .failure(let error):
                viewModel.errorMessage = error.localizedDescription
            }
        }
    }
}
