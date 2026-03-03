// swift-tools-version: 6.0
// The swift-tools-version declares the minimum version of Swift required to build this package.

import PackageDescription
import Foundation

let environment = ProcessInfo.processInfo.environment
let packageRootPath = URL(fileURLWithPath: #filePath).deletingLastPathComponent().path
let pinocchioRootPath = environment["URDFKIT_PINOCCHIO_ROOT"] ?? "\(packageRootPath)/URDFKitIKPinocchio/Vendor/pinocchio"
let pinocchioHeaderPath = "\(pinocchioRootPath)/include/pinocchio/multibody/model.hpp"

func hasPinocchioStaticLibraries(at rootPath: String) -> Bool {
    let libraryPath = "\(rootPath)/lib"
    guard let enumerator = FileManager.default.enumerator(atPath: libraryPath) else { return false }
    for case let relativePath as String in enumerator {
        let fileName = (relativePath as NSString).lastPathComponent
        if relativePath.hasSuffix(".a"),
           fileName.hasPrefix("libpinocchio")
        {
            return true
        }
    }
    return false
}

let pinocchioArtifactsAvailable = FileManager.default.fileExists(atPath: pinocchioHeaderPath)
    && hasPinocchioStaticLibraries(at: pinocchioRootPath)
let pinocchioNativeEnabled: Bool = {
    if let explicit = environment["URDFKIT_PINOCCHIO_NATIVE"] {
        return explicit == "1"
    }
    return pinocchioArtifactsAvailable
}()
let pinocchioSwiftSettings: [SwiftSetting] = pinocchioNativeEnabled
    ? [.define("URDFKIT_PINOCCHIO_NATIVE")]
    : []

let package = Package(
    name: "URDFKit",
    platforms: [
        .iOS(.v17),
        .visionOS(.v1),
        .macOS(.v14),
    ],
    products: [
        // ── Layered Modules ───────────────────────────────────────────
        .library(name: "URDFKitCore", targets: ["URDFKitCore"]),
        .library(name: "URDFKitRuntime", targets: ["URDFKitRuntime"]),
        .library(name: "URDFKitRender", targets: ["URDFKitRender"]),
        .library(name: "URDFKitRealityKit", targets: ["URDFKitRealityKit"]),
        .library(name: "URDFKitIKPinocchio", targets: ["URDFKitIKPinocchio"]),

        // ── Tools ─────────────────────────────────────────────────────
        .executable(name: "urdfkit-cli", targets: ["urdfkit-cli"]),
        .executable(name: "urdfkit-bench", targets: ["urdfkit-bench"]),
    ],
    dependencies: [
        .package(url: "https://github.com/apple/swift-argument-parser.git", from: "1.3.0"),
    ],
    targets: [
        .target(
            name: "URDFKitCore",
            dependencies: [],
            path: "URDFKitCore/Sources"
        ),
        .testTarget(
            name: "URDFKitCoreTests",
            dependencies: ["URDFKitCore"],
            path: "URDFKitCore/Tests",
            resources: [.copy("Fixtures")]
        ),

        .target(
            name: "URDFKitRuntime",
            dependencies: ["URDFKitCore"],
            path: "URDFKitRuntime/Sources"
        ),
        .testTarget(
            name: "URDFKitRuntimeTests",
            dependencies: ["URDFKitRuntime"],
            path: "URDFKitRuntime/Tests",
            resources: [.copy("Fixtures")]
        ),

        .target(
            name: "URDFKitRender",
            dependencies: ["URDFKitCore", "URDFKitRuntime"],
            path: "URDFKitRender/Sources"
        ),
        .testTarget(
            name: "URDFKitRenderTests",
            dependencies: ["URDFKitRender"],
            path: "URDFKitRender/Tests",
            resources: [.copy("Fixtures")]
        ),

        .target(
            name: "URDFKitRealityKit",
            dependencies: [
                "URDFKitCore", "URDFKitRuntime", "URDFKitRender", "URDFKitIKPinocchio",
            ],
            path: "URDFKitRealityKit/Sources"
        ),
        .testTarget(
            name: "URDFKitRealityKitTests",
            dependencies: ["URDFKitRealityKit"],
            path: "URDFKitRealityKit/Tests"
        ),

        .target(
            name: "URDFKitIKPinocchio",
            dependencies: [
                "URDFKitCore", "URDFKitRuntime",
            ],
            path: "URDFKitIKPinocchio/Sources",
            swiftSettings: pinocchioSwiftSettings
        ),
        .testTarget(
            name: "URDFKitIKPinocchioTests",
            dependencies: ["URDFKitIKPinocchio", "URDFKitCore", "URDFKitRuntime"],
            path: "URDFKitIKPinocchio/Tests"
        ),

        // ═══════════════════════════════════════════════════════════════
        // MARK: — CLI Tool
        // ═══════════════════════════════════════════════════════════════

        .executableTarget(
            name: "urdfkit-cli",
            dependencies: [
                "URDFKitCore", "URDFKitRuntime",
                .product(name: "ArgumentParser", package: "swift-argument-parser"),
            ],
            path: "URDFKitTools/urdfkit-cli/Sources"
        ),

        .executableTarget(
            name: "urdfkit-bench",
            dependencies: ["URDFKitCore", "URDFKitRuntime", "URDFKitRender"],
            path: "URDFKitTools/urdfkit-bench/Sources"
        ),
    ]
)
