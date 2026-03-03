import SwiftUI
import RealityKit
import URDFKitRealityKit
#if os(visionOS)
import Spatial
#endif

/// A RealityKit view that renders the robot entity tree.
struct RobotRealityView: View {
    @Bindable var viewModel: RobotViewModel
    /// World-space offset for the robot anchor. Use to position the robot
    /// in an immersive space (e.g. table height in front of the user).
    var worldOffset: SIMD3<Float> = .zero

    @State private var entityRoot: Entity?
    @State private var isBuilding = false
    @State private var linkPoses: [LinkID: Transform3D] = [:]

    @State private var viewYaw: Float = .pi
    @State private var viewPitch: Float = 0.35
    @State private var viewScale: Float = 1.0
    @State private var gestureStartYaw: Float?
    @State private var gestureStartPitch: Float?
    @State private var gestureStartScale: Float?

    @State private var ikTargetPose: Transform3D?
    @State private var ikDragStartPose: Transform3D?
    @State private var ikDepthStartPose: Transform3D?
    @State private var ikDepthStartMagnification: CGFloat?
    @State private var ikRotationStartPose: Transform3D?

    private let realityRenderer = RealityKitRobotRenderer()
    private let debugRenderer = SampleBoxRobotRenderer()

    var body: some View {
        RealityView { content in
            let anchor = Entity()
            anchor.name = "robotAnchor"
            anchor.position = worldOffset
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
                ensureIKHandle(on: pivot)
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
        .onChange(of: viewModel.ikEnabled) { _, enabled in
            if !enabled {
                ikTargetPose = nil
                ikDragStartPose = nil
                ikDepthStartPose = nil
                ikDepthStartMagnification = nil
                ikRotationStartPose = nil
            } else if ikTargetPose == nil {
                ikTargetPose = viewModel.currentEndEffectorPose()
            }
        }
        .task(id: runtimeID) {
            await refreshLinkPosesAndApply()
        }
        #if os(visionOS)
        .gesture(ikCombinedSpatialGesture)
        #else
        .gesture(viewControlGesture)
        .simultaneousGesture(ikTranslationGesture)
        .simultaneousGesture(ikDepthGesture)
        .simultaneousGesture(ikRotationGesture)
        #endif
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

    private var urdfToRealityKitRootPose: Transform3D {
        Transform3D(
            translation: .zero,
            rotation: simd_quatd(
                ix: Double(urdfToRealityKitRootTransform.rotation.imag.x),
                iy: Double(urdfToRealityKitRootTransform.rotation.imag.y),
                iz: Double(urdfToRealityKitRootTransform.rotation.imag.z),
                r: Double(urdfToRealityKitRootTransform.rotation.real)
            )
        )
    }

    private var realityKitToURDFRootPose: Transform3D {
        urdfToRealityKitRootPose.inverse
    }

    private var viewControlGesture: some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { value in
                guard !viewModel.ikEnabled else { return }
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
                guard !viewModel.ikEnabled else { return }
                gestureStartYaw = nil
                gestureStartPitch = nil
            }
            .simultaneously(with: MagnificationGesture()
                .onChanged { value in
                    guard !viewModel.ikEnabled else { return }
                    if gestureStartScale == nil { gestureStartScale = viewScale }
                    let start = gestureStartScale ?? viewScale
                    viewScale = min(max(start * Float(value), 0.05), 20.0)
                }
                .onEnded { _ in
                    guard !viewModel.ikEnabled else { return }
                    gestureStartScale = nil
                }
            )
    }

    private var ikTranslationGesture: some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { value in
                guard viewModel.ikEnabled else { return }
                if ikDragStartPose == nil {
                    ikDragStartPose = ikTargetPose ?? viewModel.currentEndEffectorPose()
                }
                guard let startPose = ikDragStartPose else { return }

                var rkPose = urdfToRealityKitRootPose.composed(with: startPose)
                let metersPerPoint = 0.0015 / Double(max(viewScale, 0.05))
                rkPose.translation.x -= Double(value.translation.width) * metersPerPoint
                rkPose.translation.y -= Double(value.translation.height) * metersPerPoint

                let targetPose = realityKitToURDFRootPose.composed(with: rkPose)
                ikTargetPose = targetPose
                viewModel.updateIKTarget(IKTarget(pose: targetPose))
            }
            .onEnded { _ in
                guard viewModel.ikEnabled else { return }
                ikDragStartPose = nil
                viewModel.updateIKTarget(nil)
            }
    }

    private var ikDepthGesture: some Gesture {
        MagnificationGesture()
            .onChanged { value in
                guard viewModel.ikEnabled else { return }
                if ikDepthStartPose == nil {
                    ikDepthStartPose = ikTargetPose ?? viewModel.currentEndEffectorPose()
                    ikDepthStartMagnification = value
                }
                guard let startPose = ikDepthStartPose,
                      let startScale = ikDepthStartMagnification
                else { return }

                var rkPose = urdfToRealityKitRootPose.composed(with: startPose)
                let delta = Double((value / startScale) - 1.0)
                rkPose.translation.z += delta * 0.20

                let targetPose = realityKitToURDFRootPose.composed(with: rkPose)
                ikTargetPose = targetPose
                viewModel.updateIKTarget(IKTarget(pose: targetPose))
            }
            .onEnded { _ in
                guard viewModel.ikEnabled else { return }
                ikDepthStartPose = nil
                ikDepthStartMagnification = nil
                viewModel.updateIKTarget(nil)
            }
    }

    private var ikRotationGesture: some Gesture {
        RotationGesture()
            .onChanged { angle in
                guard viewModel.ikEnabled else { return }
                if ikRotationStartPose == nil {
                    ikRotationStartPose = ikTargetPose ?? viewModel.currentEndEffectorPose()
                }
                guard let startPose = ikRotationStartPose else { return }

                var rkPose = urdfToRealityKitRootPose.composed(with: startPose)
                let yaw = simd_quatd(angle: Double(angle.radians), axis: SIMD3<Double>(0, 1, 0))
                rkPose.rotation = yaw * rkPose.rotation

                let targetPose = realityKitToURDFRootPose.composed(with: rkPose)
                ikTargetPose = targetPose
                viewModel.updateIKTarget(IKTarget(pose: targetPose))
            }
            .onEnded { _ in
                guard viewModel.ikEnabled else { return }
                ikRotationStartPose = nil
                viewModel.updateIKTarget(nil)
            }
    }

    #if os(visionOS)
    /// Combined drag + rotation gesture for visionOS immersive spaces.
    /// Both sub-gestures are composed *before* entity targeting so the
    /// system recognises them simultaneously on the same entity.
    private var ikCombinedSpatialGesture: some Gesture {
        DragGesture(minimumDistance: 0)
            .simultaneously(with: RotateGesture3D())
            .targetedToAnyEntity()
            .onChanged { value in
                guard viewModel.ikEnabled else { return }

                if ikDragStartPose == nil {
                    ikDragStartPose = ikTargetPose ?? viewModel.currentEndEffectorPose()
                }
                guard let startPose = ikDragStartPose else { return }

                var rkPose = urdfToRealityKitRootPose.composed(with: startPose)

                // --- Translation from the drag component ---
                if let drag = value.first {
                    let sceneTranslation = value.convert(drag.translation3D, from: .local, to: .scene)
                    let sceneDelta = SIMD3<Double>(
                        Double(sceneTranslation.x),
                        Double(sceneTranslation.y),
                        Double(sceneTranslation.z)
                    )

                    let pivotQuatF = simd_quatf(angle: viewYaw, axis: SIMD3<Float>(0, 1, 0))
                        * simd_quatf(angle: viewPitch, axis: SIMD3<Float>(1, 0, 0))
                    let pivotQuat = simd_quatd(
                        ix: Double(pivotQuatF.imag.x),
                        iy: Double(pivotQuatF.imag.y),
                        iz: Double(pivotQuatF.imag.z),
                        r: Double(pivotQuatF.real)
                    )
                    let pivotLocalDelta = pivotQuat.inverse.act(sceneDelta)
                        / Double(max(viewScale, 0.05))

                    rkPose.translation += pivotLocalDelta
                }

                // --- Rotation from the rotate component ---
                if let rotate = value.second {
                    let q = rotate.rotation.quaternion
                    let deltaQuat = simd_quatd(
                        ix: q.vector.x,
                        iy: q.vector.y,
                        iz: q.vector.z,
                        r: q.vector.w
                    )
                    rkPose.rotation = deltaQuat * rkPose.rotation
                }

                let targetPose = realityKitToURDFRootPose.composed(with: rkPose)
                ikTargetPose = targetPose
                viewModel.updateIKTarget(IKTarget(pose: targetPose))
            }
            .onEnded { _ in
                guard viewModel.ikEnabled else { return }
                ikDragStartPose = nil
                viewModel.updateIKTarget(nil)
            }
    }
    #endif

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

            if viewModel.ikEnabled,
               let eeID = viewModel.ikEndEffectorLinkID,
               ikDragStartPose == nil,
               ikDepthStartPose == nil,
               ikRotationStartPose == nil {
                ikTargetPose = poses[eeID]
            }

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

    private func ensureIKHandle(on pivot: Entity) {
        if !viewModel.ikEnabled {
            if let existing = pivot.children.first(where: { $0.name == "ik_handle" }) {
                existing.removeFromParent()
            }
            return
        }

        let handle: Entity
        if let existing = pivot.children.first(where: { $0.name == "ik_handle" }) {
            handle = existing
        } else {
            handle = makeIKHandleEntity()
            pivot.addChild(handle)
        }

        if ikTargetPose == nil {
            ikTargetPose = viewModel.currentEndEffectorPose()
        }
        if let targetPose = ikTargetPose {
            let rkPose = urdfToRealityKitRootPose.composed(with: targetPose)
            handle.transform = transform(from: rkPose)
        }
    }

    private func makeIKHandleEntity() -> Entity {
        let root = Entity()
        root.name = "ik_handle"

        let sphere = ModelEntity(
            mesh: .generateSphere(radius: 0.015),
            materials: [SimpleMaterial(color: .orange, isMetallic: true)]
        )
        sphere.name = "ik_handle_sphere"
        root.addChild(sphere)

        let axisLength: Float = 0.05
        let axisThickness: Float = 0.003

        let xAxis = ModelEntity(
            mesh: .generateBox(width: axisLength, height: axisThickness, depth: axisThickness),
            materials: [SimpleMaterial(color: .red, isMetallic: false)]
        )
        xAxis.position = SIMD3<Float>(axisLength / 2, 0, 0)
        root.addChild(xAxis)

        let yAxis = ModelEntity(
            mesh: .generateBox(width: axisThickness, height: axisLength, depth: axisThickness),
            materials: [SimpleMaterial(color: .green, isMetallic: false)]
        )
        yAxis.position = SIMD3<Float>(0, axisLength / 2, 0)
        root.addChild(yAxis)

        let zAxis = ModelEntity(
            mesh: .generateBox(width: axisThickness, height: axisThickness, depth: axisLength),
            materials: [SimpleMaterial(color: .blue, isMetallic: false)]
        )
        zAxis.position = SIMD3<Float>(0, 0, axisLength / 2)
        root.addChild(zAxis)

        root.components.set(CollisionComponent(shapes: [.generateSphere(radius: 0.05)]))
#if os(visionOS)
        root.components.set(InputTargetComponent(allowedInputTypes: .all))
#endif

        return root
    }

    private func transform(from pose: Transform3D) -> Transform {
        Transform(
            scale: .one,
            rotation: simd_quatf(
                ix: Float(pose.rotation.imag.x),
                iy: Float(pose.rotation.imag.y),
                iz: Float(pose.rotation.imag.z),
                r: Float(pose.rotation.real)
            ),
            translation: SIMD3<Float>(pose.translation)
        )
    }
}

private struct TaskIdentity: Equatable {
    let runtimeID: ObjectIdentifier?
    let debug: Bool
}
