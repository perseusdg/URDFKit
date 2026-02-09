import Foundation
import RealityKit
import simd
import URDFKitRender
import URDFKitCore

#if canImport(AppKit)
import AppKit
#endif
#if canImport(UIKit)
import UIKit
#endif

/// Builds and updates a RealityKit entity tree for a robot.
public final class RealityKitRobotRenderer: @unchecked Sendable {

    /// Build a RealityKit entity tree from the robot runtime.
    ///
    /// Each link becomes a named Entity in the tree.
    /// Geometries are added as child entities with appropriate meshes.
    @MainActor
    public func buildEntities(runtime: RobotRuntime) async throws -> Entity {
        let scene = runtime.sceneDescription()
        let poses = try runtime.currentLinkPoses()

        let rootEntity = Entity()
        rootEntity.name = "robot_\(runtime.robot.name)"

        try await buildEntityTree(
            node: scene.rootNode,
            parentEntity: rootEntity,
            parentWorldPose: .identity,
            scene: scene,
            poses: poses,
            runtime: runtime
        )

        return rootEntity
    }

    /// Update transforms on the existing entity tree.
    @MainActor
    public func updateTransforms(entityRoot: Entity, linkPoses: [Link.ID: Transform3D]) {
        updateEntityTransforms(entity: entityRoot, parentWorldPose: .identity, linkPoses: linkPoses)
    }

    // MARK: - Private

    @MainActor
    private func buildEntityTree(
        node: RobotNode,
        parentEntity: Entity,
        parentWorldPose: Transform3D,
        scene: RobotSceneDescription,
        poses: [Link.ID: Transform3D],
        runtime: RobotRuntime
    ) async throws {
        let linkEntity = Entity()
        linkEntity.name = "link_\(node.linkID)"

        // Set initial local transform (entities are parented by link hierarchy).
        if let worldPose = poses[node.linkID] {
            let localPose = parentWorldPose.inverse.composed(with: worldPose)
            linkEntity.transform = realityKitTransform(from: localPose)
        }

        // Add geometry entities
        if let geometries = scene.geometries[node.linkID] {
            for (index, geo) in geometries.enumerated() {
                let geoEntity = try await createGeometryEntity(geo, runtime: runtime)
                geoEntity.name = "geo_\(node.linkID)_\(index)"

                // Apply visual origin offset if available
                if let link = runtime.modelIndex.linkByID[node.linkID],
                   index < link.visuals.count,
                   let origin = link.visuals[index].origin {
                    let originTransform = transformFromOrigin(xyz: origin.xyz, rpy: origin.rpy)
                    var t = realityKitTransform(from: originTransform)
                    t.scale = geoEntity.transform.scale
                    geoEntity.transform = t
                }

                linkEntity.addChild(geoEntity)
            }
        }

        parentEntity.addChild(linkEntity)

        let thisWorldPose = poses[node.linkID] ?? parentWorldPose

        // Recurse
        for child in node.children {
            try await buildEntityTree(
                node: child,
                parentEntity: linkEntity,
                parentWorldPose: thisWorldPose,
                scene: scene,
                poses: poses,
                runtime: runtime
            )
        }
    }

    @MainActor
    private func createGeometryEntity(_ geo: RenderableGeometry, runtime: RobotRuntime) async throws -> Entity {
        let entity = Entity()

        switch geo {
        case .box(let size, let material):
            let meshResource = MeshResource.generateBox(
                width: size.x, height: size.y, depth: size.z
            )
            let mat = makeMaterial(from: material)
            entity.components.set(ModelComponent(mesh: meshResource, materials: [mat]))

        case .cylinder(let radius, let length, let material):
            // Generate cylinder using a box approximation for maximum compatibility
            // RealityKit's generateCylinder requires macOS 15+
            let meshResource: MeshResource
            if #available(macOS 15.0, iOS 18.0, visionOS 2.0, *) {
                meshResource = MeshResource.generateCylinder(
                    height: length, radius: radius
                )
            } else {
                // Fallback: use a box with similar dimensions
                meshResource = MeshResource.generateBox(
                    width: radius * 2, height: length, depth: radius * 2
                )
            }
            let mat = makeMaterial(from: material)
            entity.components.set(ModelComponent(mesh: meshResource, materials: [mat]))

        case .sphere(let radius, let material):
            let meshResource = MeshResource.generateSphere(radius: radius)
            let mat = makeMaterial(from: material)
            entity.components.set(ModelComponent(mesh: meshResource, materials: [mat]))

        case .mesh(let meshRef, let material):
            // Try to load the mesh via the runtime's mesh loader
            do {
                let meshData = try await runtime.meshLoader.loadMesh(for: meshRef, resolver: runtime.assetResolver, mode: .renderTime)
                let meshResource = try meshDataToMeshResource(meshData)
                let mat = makeMaterial(from: material)
                entity.components.set(ModelComponent(mesh: meshResource, materials: [mat]))
                if let s = meshRef.scale {
                    entity.scale = SIMD3<Float>(Float(s.x), Float(s.y), Float(s.z))
                }
            } catch {
                // Fallback: show a small box as placeholder
                let fallback = MeshResource.generateBox(size: 0.02)
                let mat = SimpleMaterial(color: .gray, isMetallic: false)
                entity.components.set(ModelComponent(mesh: fallback, materials: [mat]))
            }
        }

        return entity
    }

    @MainActor
    private func makeMaterial(from material: URDFKitCore.Material?) -> RealityKit.Material {
        guard let mat = material, let color = mat.color else {
            return SimpleMaterial(color: .gray, isMetallic: false)
        }

        #if canImport(UIKit)
        let platformColor = UIColor(
            red: CGFloat(color.r),
            green: CGFloat(color.g),
            blue: CGFloat(color.b),
            alpha: CGFloat(color.a)
        )
        #elseif canImport(AppKit)
        let platformColor = NSColor(
            red: CGFloat(color.r),
            green: CGFloat(color.g),
            blue: CGFloat(color.b),
            alpha: CGFloat(color.a)
        )
        #endif

        return SimpleMaterial(color: platformColor, isMetallic: false)
    }

    @MainActor
    private func meshDataToMeshResource(_ meshData: MeshData) throws -> MeshResource {
        var descriptor = MeshDescriptor(name: "urdfMesh")
        descriptor.positions = MeshBuffer(meshData.positions)
        if let normals = meshData.normals {
            descriptor.normals = MeshBuffer(normals)
        }
        if let uvs = meshData.uvs {
            descriptor.textureCoordinates = MeshBuffer(uvs)
        }
        descriptor.primitives = .triangles(meshData.indices)

        return try MeshResource.generate(from: [descriptor])
    }

    @MainActor
    private func updateEntityTransforms(entity: Entity, parentWorldPose: Transform3D, linkPoses: [Link.ID: Transform3D]) {
        var nextParentWorldPose = parentWorldPose

        // If this entity is a link entity, update its local transform from world poses.
        if entity.name.hasPrefix("link_") {
            let linkID = LinkID(rawValue: String(entity.name.dropFirst(5)))
            if let worldPose = linkPoses[linkID] {
                let localPose = parentWorldPose.inverse.composed(with: worldPose)
                entity.transform = realityKitTransform(from: localPose)
                nextParentWorldPose = worldPose
            }
        }

        for child in entity.children {
            updateEntityTransforms(entity: child, parentWorldPose: nextParentWorldPose, linkPoses: linkPoses)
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

    public init() {}
}
