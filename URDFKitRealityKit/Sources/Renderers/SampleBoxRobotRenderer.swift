import Foundation
import RealityKit
import simd
import URDFKitRender

/// Debug renderer that creates simple box + axes entities for each link.
///
/// Ignores meshes entirely — useful when assets are missing/broken
/// or to validate kinematics quickly.
public final class SampleBoxRobotRenderer: @unchecked Sendable {

    public init() {}

    /// Build a debug entity tree with boxes and axes for each link.
    @MainActor
    public func buildEntities(runtime: RobotRuntime) throws -> Entity {
        let scene = runtime.sceneDescription()
        let poses = try runtime.currentLinkPoses()

        let rootEntity = Entity()
        rootEntity.name = "robot_debug_\(runtime.robot.name)"

        buildEntityTree(
            node: scene.rootNode,
            parentEntity: rootEntity,
            parentWorldPose: .identity,
            poses: poses,
            runtime: runtime
        )

        return rootEntity
    }

    /// Update transforms on the existing debug entity tree.
    @MainActor
    public func updateTransforms(entityRoot: Entity, linkPoses: [Link.ID: Transform3D]) {
        updateEntityTransformsRecursive(entity: entityRoot, parentWorldPose: .identity, linkPoses: linkPoses)
    }

    // MARK: - Private

    @MainActor
    private func buildEntityTree(
        node: RobotNode,
        parentEntity: Entity,
        parentWorldPose: Transform3D,
        poses: [Link.ID: Transform3D],
        runtime: RobotRuntime
    ) {
        let linkEntity = Entity()
        linkEntity.name = "link_\(node.linkID)"

        // Set initial local transform (entities are parented by link hierarchy).
        if let worldPose = poses[node.linkID] {
            let localPose = parentWorldPose.inverse.composed(with: worldPose)
            linkEntity.transform = realityKitTransform(from: localPose)
        }

        // Add a small box representing this link
        let box = MeshResource.generateBox(size: 0.03)
        let boxMat = SimpleMaterial(color: .cyan, isMetallic: false)
        let boxEntity = ModelEntity(mesh: box, materials: [boxMat])
        boxEntity.name = "debug_box_\(node.linkID)"
        linkEntity.addChild(boxEntity)

        // Add coordinate axes
        addAxes(to: linkEntity, linkID: node.linkID)

        parentEntity.addChild(linkEntity)

        let thisWorldPose = poses[node.linkID] ?? parentWorldPose

        // Recurse
        for child in node.children {
            buildEntityTree(
                node: child,
                parentEntity: linkEntity,
                parentWorldPose: thisWorldPose,
                poses: poses,
                runtime: runtime
            )
        }
    }

    @MainActor
    private func addAxes(to entity: Entity, linkID: LinkID) {
        let axisLength: Float = 0.05
        let axisThickness: Float = 0.003

        // X axis — red
        let xAxis = ModelEntity(
            mesh: .generateBox(width: axisLength, height: axisThickness, depth: axisThickness),
            materials: [SimpleMaterial(color: .red, isMetallic: false)]
        )
        xAxis.position = SIMD3<Float>(axisLength / 2, 0, 0)
        xAxis.name = "axis_x_\(linkID.rawValue)"
        entity.addChild(xAxis)

        // Y axis — green
        let yAxis = ModelEntity(
            mesh: .generateBox(width: axisThickness, height: axisLength, depth: axisThickness),
            materials: [SimpleMaterial(color: .green, isMetallic: false)]
        )
        yAxis.position = SIMD3<Float>(0, axisLength / 2, 0)
        yAxis.name = "axis_y_\(linkID.rawValue)"
        entity.addChild(yAxis)

        // Z axis — blue
        let zAxis = ModelEntity(
            mesh: .generateBox(width: axisThickness, height: axisThickness, depth: axisLength),
            materials: [SimpleMaterial(color: .blue, isMetallic: false)]
        )
        zAxis.position = SIMD3<Float>(0, 0, axisLength / 2)
        zAxis.name = "axis_z_\(linkID.rawValue)"
        entity.addChild(zAxis)
    }

    @MainActor
    private func updateEntityTransformsRecursive(entity: Entity, parentWorldPose: Transform3D, linkPoses: [Link.ID: Transform3D]) {
        var nextParentWorldPose = parentWorldPose

        if entity.name.hasPrefix("link_") {
            let linkID = LinkID(rawValue: String(entity.name.dropFirst(5)))
            if let worldPose = linkPoses[linkID] {
                let localPose = parentWorldPose.inverse.composed(with: worldPose)
                entity.transform = realityKitTransform(from: localPose)
                nextParentWorldPose = worldPose
            }
        }

        for child in entity.children {
            updateEntityTransformsRecursive(entity: child, parentWorldPose: nextParentWorldPose, linkPoses: linkPoses)
        }
    }

    @MainActor
    private func realityKitTransform(from pose: Transform3D) -> Transform {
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
