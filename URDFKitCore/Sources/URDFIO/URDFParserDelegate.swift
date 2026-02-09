import Foundation

// MARK: - XMLParser Delegate

final class URDFParserDelegate: NSObject, XMLParserDelegate {
    var parseError: URDFParseError?

    // Accumulated data
    private var robotName: String = ""
    private var links: [Link] = []
    private var joints: [Joint] = []
    private var globalMaterials: [String: Material] = [:]

    // Parse state stack
    private var elementStack: [String] = []

    // Current link
    private var currentLinkName: String?
    private var currentVisuals: [Visual] = []
    private var currentCollisions: [Collision] = []

    // Current visual/collision
    private var currentVisualName: String?
    private var currentVisualOrigin: Origin?
    private var currentVisualGeometry: Geometry?
    private var currentVisualMaterial: Material?

    private var currentCollisionName: String?
    private var currentCollisionOrigin: Origin?
    private var currentCollisionGeometry: Geometry?

    // Current joint
    private var currentJointName: String?
    private var currentJointType: JointType?
    private var currentJointParent: LinkID?
    private var currentJointChild: LinkID?
    private var currentJointOrigin: Origin?
    private var currentJointAxis: Axis?
    private var currentJointLimit: JointLimit?
    private var currentJointMimic: Mimic?

    // Whether we're inside a visual, collision, or joint context
    private var inVisual = false
    private var inCollision = false
    private var inJoint = false

    // Current material context (for top-level material definitions)
    private var inGlobalMaterial = false
    private var currentMaterialName: String?
    private var currentMaterialColor: (r: Double, g: Double, b: Double, a: Double)?
    private var currentMaterialTexture: String?

    private var parentElement: String { elementStack.count >= 2 ? elementStack[elementStack.count - 2] : "" }

    func buildRobotModel() throws -> RobotModel {
        // Determine root link: a link that is never a child in any joint
        let childLinkNames = Set(joints.map(\.childLink))
        let rootLinks = links.filter { !childLinkNames.contains($0.id) }

        guard let rootLink = rootLinks.first else {
            throw URDFParseError.malformedXML("No root link found — every link appears as a child joint target")
        }

        // Validate all joint references
        let linkNames = Set(links.map(\.id))
        for joint in joints {
            if !linkNames.contains(joint.parentLink) {
                throw URDFParseError.unknownLink(joint.parentLink.rawValue)
            }
            if !linkNames.contains(joint.childLink) {
                throw URDFParseError.unknownLink(joint.childLink.rawValue)
            }
        }

        // Resolve material references in visuals
        var resolvedLinks = links
        for i in resolvedLinks.indices {
            for j in resolvedLinks[i].visuals.indices {
                if let matName = resolvedLinks[i].visuals[j].material?.name,
                   resolvedLinks[i].visuals[j].material?.color == nil,
                   let globalMat = globalMaterials[matName] {
                    resolvedLinks[i].visuals[j].material = globalMat
                }
            }
        }

        return RobotModel(
            name: robotName,
            links: resolvedLinks,
            joints: joints,
            rootLink: rootLink.id
        )
    }

    // MARK: - XMLParserDelegate

    func parser(
        _ parser: XMLParser,
        didStartElement elementName: String,
        namespaceURI: String?,
        qualifiedName qName: String?,
        attributes attributeDict: [String: String]
    ) {
        elementStack.append(elementName)

        switch elementName {
        case "robot":
            robotName = attributeDict["name"] ?? "unnamed"

        case "link":
            currentLinkName = attributeDict["name"]
            currentVisuals = []
            currentCollisions = []
            if currentLinkName == nil {
                parseError = .missingRequiredAttribute(element: "link", attribute: "name")
                parser.abortParsing()
            }

        case "visual":
            inVisual = true
            currentVisualName = attributeDict["name"]
            currentVisualOrigin = nil
            currentVisualGeometry = nil
            currentVisualMaterial = nil

        case "collision":
            inCollision = true
            currentCollisionName = attributeDict["name"]
            currentCollisionOrigin = nil
            currentCollisionGeometry = nil

        case "joint":
            inJoint = true
            currentJointName = attributeDict["name"]
            if let typeStr = attributeDict["type"] {
                currentJointType = JointType(rawValue: typeStr)
            }
            currentJointParent = nil
            currentJointChild = nil
            currentJointOrigin = nil
            currentJointAxis = nil
            currentJointLimit = nil
            currentJointMimic = nil
            if currentJointName == nil {
                parseError = .missingRequiredAttribute(element: "joint", attribute: "name")
                parser.abortParsing()
            }

        case "origin":
            let origin = parseOrigin(attributeDict)
            if inVisual {
                currentVisualOrigin = origin
            } else if inCollision {
                currentCollisionOrigin = origin
            } else if inJoint {
                currentJointOrigin = origin
            }

        case "geometry":
            break // handled by children

        case "box":
            if let sizeStr = attributeDict["size"],
               let (x, y, z) = URDFParserNumberParsing.parse3(sizeStr) {
                let geo = Geometry.box(size: (x: x, y: y, z: z))
                assignGeometry(geo)
            }

        case "cylinder":
            if let radiusStr = attributeDict["radius"], let lengthStr = attributeDict["length"],
               let radius = Double(radiusStr), let length = Double(lengthStr) {
                assignGeometry(.cylinder(radius: radius, length: length))
            }

        case "sphere":
            if let radiusStr = attributeDict["radius"], let radius = Double(radiusStr) {
                assignGeometry(.sphere(radius: radius))
            }

        case "mesh":
            if let filename = attributeDict["filename"] {
                var scale: (x: Double, y: Double, z: Double)?
                if let scaleStr = attributeDict["scale"],
                   let (x, y, z) = URDFParserNumberParsing.parse3(scaleStr) {
                    scale = (x: x, y: y, z: z)
                }
                assignGeometry(.mesh(MeshRef(uri: filename, scale: scale)))
            }

        case "material":
            if inVisual {
                currentVisualMaterial = Material(name: attributeDict["name"])
            } else if parentElement == "robot" && !inJoint {
                // Top-level material definition
                inGlobalMaterial = true
                currentMaterialName = attributeDict["name"]
                currentMaterialColor = nil
                currentMaterialTexture = nil
            }

        case "color":
            if let rgbaStr = attributeDict["rgba"],
               let (r, g, b, a) = URDFParserNumberParsing.parse4(rgbaStr) {
                let color = (r: r, g: g, b: b, a: a)
                if inVisual {
                    currentVisualMaterial = Material(
                        name: currentVisualMaterial?.name,
                        color: color,
                        texture: currentVisualMaterial?.texture
                    )
                } else if inGlobalMaterial {
                    currentMaterialColor = color
                }
            }

        case "texture":
            if let filename = attributeDict["filename"] {
                if inVisual {
                    currentVisualMaterial = Material(
                        name: currentVisualMaterial?.name,
                        color: currentVisualMaterial?.color,
                        texture: filename
                    )
                } else if inGlobalMaterial {
                    currentMaterialTexture = filename
                }
            }

        case "parent":
            if inJoint {
                if let link = attributeDict["link"] {
                    currentJointParent = LinkID(rawValue: link)
                }
            }

        case "child":
            if inJoint {
                if let link = attributeDict["link"] {
                    currentJointChild = LinkID(rawValue: link)
                }
            }

        case "axis":
            if inJoint, let xyzStr = attributeDict["xyz"],
               let (x, y, z) = URDFParserNumberParsing.parse3(xyzStr) {
                currentJointAxis = Axis(x: x, y: y, z: z)
            }

        case "limit":
            if inJoint {
                currentJointLimit = JointLimit(
                    lower: Double(attributeDict["lower"] ?? "0") ?? 0,
                    upper: Double(attributeDict["upper"] ?? "0") ?? 0,
                    effort: Double(attributeDict["effort"] ?? "0") ?? 0,
                    velocity: Double(attributeDict["velocity"] ?? "0") ?? 0
                )
            }

        case "mimic":
            if inJoint, let jointName = attributeDict["joint"] {
                currentJointMimic = Mimic(
                    jointName: JointID(rawValue: jointName),
                    multiplier: Double(attributeDict["multiplier"] ?? "1") ?? 1,
                    offset: Double(attributeDict["offset"] ?? "0") ?? 0
                )
            }

        default:
            break
        }
    }

    func parser(
        _ parser: XMLParser,
        didEndElement elementName: String,
        namespaceURI: String?,
        qualifiedName qName: String?
    ) {
        defer {
            _ = elementStack.popLast()
        }

        switch elementName {
        case "link":
            if let name = currentLinkName {
                links.append(Link(
                    name: name,
                    visuals: currentVisuals,
                    collisions: currentCollisions
                ))
            }
            currentLinkName = nil

        case "visual":
            if let geometry = currentVisualGeometry {
                currentVisuals.append(Visual(
                    name: currentVisualName,
                    origin: currentVisualOrigin,
                    geometry: geometry,
                    material: currentVisualMaterial
                ))
            }
            inVisual = false

        case "collision":
            if let geometry = currentCollisionGeometry {
                currentCollisions.append(Collision(
                    name: currentCollisionName,
                    origin: currentCollisionOrigin,
                    geometry: geometry
                ))
            }
            inCollision = false

        case "joint":
            if let name = currentJointName,
               let type = currentJointType,
               let parent = currentJointParent,
               let child = currentJointChild {
                joints.append(Joint(
                    name: name,
                    type: type,
                    parentLink: parent,
                    childLink: child,
                    origin: currentJointOrigin,
                    axis: currentJointAxis ?? .defaultAxis,
                    limit: currentJointLimit,
                    mimic: currentJointMimic
                ))
            }
            inJoint = false

        case "material":
            if inGlobalMaterial {
                if let name = currentMaterialName {
                    globalMaterials[name] = Material(
                        name: name,
                        color: currentMaterialColor,
                        texture: currentMaterialTexture
                    )
                }
                inGlobalMaterial = false
            }

        default:
            break
        }
    }

    func parser(_ parser: XMLParser, parseErrorOccurred parseError: Error) {
        if self.parseError == nil {
            self.parseError = .malformedXML(parseError.localizedDescription)
        }
    }

    // MARK: - Helpers

    private func assignGeometry(_ geo: Geometry) {
        if inVisual {
            currentVisualGeometry = geo
        } else if inCollision {
            currentCollisionGeometry = geo
        }
    }

    private func parseOrigin(_ attrs: [String: String]) -> Origin {
        var xyz: (x: Double, y: Double, z: Double) = (0, 0, 0)
        var rpy: (roll: Double, pitch: Double, yaw: Double) = (0, 0, 0)

        if let xyzStr = attrs["xyz"],
           let (x, y, z) = URDFParserNumberParsing.parse3(xyzStr) {
            xyz = (x, y, z)
        }
        if let rpyStr = attrs["rpy"],
           let (r, p, y) = URDFParserNumberParsing.parse3(rpyStr) {
            rpy = (r, p, y)
        }
        return Origin(xyz: xyz, rpy: rpy)
    }
}
