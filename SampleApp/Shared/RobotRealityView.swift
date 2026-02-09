import SwiftUI
import RealityKit
import URDFKitRealityKit

/// A RealityKit view that renders the robot entity tree.
struct RobotRealityView: View {
    @Bindable var viewModel: RobotViewModel

    @State private var entityRoot: Entity?
    @State private var isBuilding = false
    @State private var linkPoses: [LinkID: Transform3D] = [:]

    @State private var viewYaw: Float = 0
    @State private var viewPitch: Float = 0.35
    @State private var viewScale: Float = 1.0
    @State private var gestureStartYaw: Float?
    @State private var gestureStartPitch: Float?
    @State private var gestureStartScale: Float?

    private let realityRenderer = RealityKitRobotRenderer()
    private let debugRenderer = SampleBoxRobotRenderer()

    var body: some View {
        RealityView { content in
            let anchor = Entity()
            anchor.name = "robotAnchor"
            let pivot = Entity()
            pivot.name = "robotPivot"
            anchor.addChild(pivot)
            content.add(anchor)
        } update: { content in
            guard let anchor = content.entities.first(where: { $0.name == "robotAnchor" }) else { return }
            let pivot: Entity
            if let existingPivot = anchor.children.first(where: { $0.name == "robotPivot" }) {
                pivot = existingPivot
            } else {
                let created = Entity()
                created.name = "robotPivot"
                anchor.addChild(created)
                pivot = created
            }

            pivot.transform = Transform(
                scale: SIMD3<Float>(repeating: viewScale),
                rotation: simd_quatf(angle: viewYaw, axis: SIMD3<Float>(0, 1, 0))
                    * simd_quatf(angle: viewPitch, axis: SIMD3<Float>(1, 0, 0)),
                translation: .zero
            )

            if let entity = entityRoot {
                // Attach entity to anchor if not already parented
                if entity.parent !== pivot {
                    for child in pivot.children
                    where child.name.hasPrefix("robot_") || child.name.hasPrefix("robot_debug_") {
                        child.removeFromParent()
                    }
                    pivot.addChild(entity)
                }

                entity.transform = urdfToRealityKitRootTransform
            } else {
                // No entity — clear pivot
                for child in pivot.children {
                    child.removeFromParent()
                }
            }
        }
        .task(id: TaskIdentity(runtimeID: runtimeID, debug: viewModel.useDebugRenderer)) {
            await rebuildEntities()
        }
        .onChange(of: viewModel.jointValues) { _, _ in
            Task { await refreshLinkPosesAndApply() }
        }
        .task(id: runtimeID) {
            await refreshLinkPosesAndApply()
        }
        .gesture(viewControlGesture)
    }

    private var runtimeID: ObjectIdentifier? {
        viewModel.runtime.map(ObjectIdentifier.init)
    }

    private var urdfToRealityKitRootTransform: Transform {
        // URDF/ROS convention (REP 103): +X forward, +Y left, +Z up (right-handed).
        // RealityKit convention: +X right, +Y up, -Z forward (right-handed).
        //
        // Mapping URDF basis to RealityKit basis:
        //   X_rk = -Y_urdf,  Y_rk = Z_urdf,  Z_rk = -X_urdf
        //
        // This is a pure rotation, applied at the robot root.
        let m = simd_float3x3(
            SIMD3<Float>(0, 0, -1),
            SIMD3<Float>(-1, 0, 0),
            SIMD3<Float>(0, 1, 0)
        )
        return Transform(scale: .one, rotation: simd_quatf(m), translation: .zero)
    }

    private var viewControlGesture: some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { value in
                if gestureStartYaw == nil {
                    gestureStartYaw = viewYaw
                    gestureStartPitch = viewPitch
                }

                let startYaw = gestureStartYaw ?? viewYaw
                let startPitch = gestureStartPitch ?? viewPitch

                viewYaw = startYaw + Float(value.translation.width) * 0.01
                viewPitch = startPitch + Float(value.translation.height) * 0.01
                viewPitch = min(max(viewPitch, -1.2), 1.2)
            }
            .onEnded { _ in
                gestureStartYaw = nil
                gestureStartPitch = nil
            }
            .simultaneously(with: MagnificationGesture()
                .onChanged { value in
                    if gestureStartScale == nil { gestureStartScale = viewScale }
                    let start = gestureStartScale ?? viewScale
                    viewScale = min(max(start * Float(value), 0.05), 20.0)
                }
                .onEnded { _ in
                    gestureStartScale = nil
                }
            )
    }

    private func rebuildEntities() async {
        guard let runtime = viewModel.runtime, !isBuilding else { return }
        isBuilding = true
        defer { isBuilding = false }

        do {
            let newEntity: Entity
            if viewModel.useDebugRenderer {
                newEntity = try debugRenderer.buildEntities(runtime: runtime)
            } else {
                newEntity = try await realityRenderer.buildEntities(runtime: runtime)
            }

            // Replace old entity
            if let old = entityRoot {
                old.removeFromParent()
            }
            entityRoot = newEntity
            // Note: Entity is attached to the scene in the `update` closure.
            await refreshLinkPosesAndApply()
        } catch {
            print("Failed to build entities: \(error)")
        }
    }

    @MainActor
    private func refreshLinkPosesAndApply() async {
        guard let runtime = viewModel.runtime else {
            linkPoses = [:]
            return
        }

        do {
            let poses = try runtime.currentLinkPoses()
            linkPoses = poses
            if let root = entityRoot {
                if viewModel.useDebugRenderer {
                    debugRenderer.updateTransforms(entityRoot: root, linkPoses: poses)
                } else {
                    realityRenderer.updateTransforms(entityRoot: root, linkPoses: poses)
                }
            }
        } catch {
            linkPoses = [:]
        }
    }
}

private struct TaskIdentity: Equatable {
    let runtimeID: ObjectIdentifier?
    let debug: Bool
}
