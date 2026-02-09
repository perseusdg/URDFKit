import Foundation
import URDFKitCore

/// Describes the scene tree for rendering.
public struct RobotSceneDescription: Sendable {
    /// Tree of link nodes.
    public var rootNode: RobotNode
    /// Renderable geometries per link.
    public var geometries: [Link.ID: [RenderableGeometry]]

    public init(rootNode: RobotNode, geometries: [Link.ID: [RenderableGeometry]]) {
        self.rootNode = rootNode
        self.geometries = geometries
    }
}

/// A node in the robot scene tree, corresponding to a link.
public struct RobotNode: Sendable {
    public var linkID: Link.ID
    public var children: [RobotNode]

    public init(linkID: Link.ID, children: [RobotNode] = []) {
        self.linkID = linkID
        self.children = children
    }
}

/// A renderable geometry element for a link.
public enum RenderableGeometry: Sendable {
    case box(size: (x: Float, y: Float, z: Float), material: Material?)
    case cylinder(radius: Float, length: Float, material: Material?)
    case sphere(radius: Float, material: Material?)
    case mesh(MeshRef, material: Material?)
}

/// Build a `RobotSceneDescription` from a `RobotModel`.
public func buildSceneDescription(from robot: RobotModel) -> RobotSceneDescription {
    buildSceneDescription(from: robot, index: robot.makeIndex())
}

/// Build a `RobotSceneDescription` from a `RobotModel` using a precomputed index.
public func buildSceneDescription(from robot: RobotModel, index: RobotModelIndex) -> RobotSceneDescription {
    let rootNode = buildNodeTree(robot: robot, index: index, linkID: robot.rootLink)
    var geometries: [Link.ID: [RenderableGeometry]] = [:]

    for link in robot.links {
        var linkGeos: [RenderableGeometry] = []
        for visual in link.visuals {
            switch visual.geometry {
            case .box(let size):
                linkGeos.append(.box(
                    size: (Float(size.x), Float(size.y), Float(size.z)),
                    material: visual.material
                ))
            case .cylinder(let radius, let length):
                linkGeos.append(.cylinder(
                    radius: Float(radius),
                    length: Float(length),
                    material: visual.material
                ))
            case .sphere(let radius):
                linkGeos.append(.sphere(radius: Float(radius), material: visual.material))
            case .mesh(let ref):
                linkGeos.append(.mesh(ref, material: visual.material))
            }
        }
        if !linkGeos.isEmpty {
            geometries[link.id] = linkGeos
        }
    }

    return RobotSceneDescription(rootNode: rootNode, geometries: geometries)
}

private func buildNodeTree(robot: RobotModel, index: RobotModelIndex, linkID: Link.ID) -> RobotNode {
    let childJoints = index.childJointsByParent[linkID] ?? []
    let children = childJoints.map { joint in
        buildNodeTree(robot: robot, index: index, linkID: joint.childLink)
    }
    return RobotNode(linkID: linkID, children: children)
}
