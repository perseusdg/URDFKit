import Foundation

public enum RobotBuildError: Error, Sendable, CustomStringConvertible {
    case duplicateLinkID(LinkID)
    case duplicateJointID(JointID)
    case unknownLinkReferenced(link: LinkID, joint: JointID)
    case missingRootLink
    case ambiguousRootLinks([LinkID])
    case jointBuilderMissingParent(JointID)
    case jointBuilderMissingChild(JointID)

    public var description: String {
        switch self {
        case .duplicateLinkID(let id):
            return "Duplicate link ID: '\(id)'"
        case .duplicateJointID(let id):
            return "Duplicate joint ID: '\(id)'"
        case .unknownLinkReferenced(let link, let joint):
            return "Joint '\(joint)' references unknown link '\(link)'"
        case .missingRootLink:
            return "No root link could be determined."
        case .ambiguousRootLinks(let roots):
            return "Ambiguous root links: \(roots.map(\.rawValue).joined(separator: ", "))"
        case .jointBuilderMissingParent(let id):
            return "Joint '\(id)' is missing a parent link."
        case .jointBuilderMissingChild(let id):
            return "Joint '\(id)' is missing a child link."
        }
    }
}

public struct JointBuilder: Sendable {
    public var id: JointID
    public var type: JointType
    public var parentLink: LinkID?
    public var childLink: LinkID?
    public var origin: Origin?
    public var axis: Axis
    public var limit: JointLimit?
    public var mimic: Mimic?

    public init(_ name: String, type: JointType) {
        self.id = JointID(rawValue: name)
        self.type = type
        self.parentLink = nil
        self.childLink = nil
        self.origin = nil
        self.axis = .defaultAxis
        self.limit = nil
        self.mimic = nil
    }

    public func parent(_ link: LinkID) -> Self {
        var copy = self
        copy.parentLink = link
        return copy
    }

    public func parent(_ linkName: String) -> Self {
        parent(LinkID(rawValue: linkName))
    }

    public func child(_ link: LinkID) -> Self {
        var copy = self
        copy.childLink = link
        return copy
    }

    public func child(_ linkName: String) -> Self {
        child(LinkID(rawValue: linkName))
    }

    public func origin(xyz: (x: Double, y: Double, z: Double), rpy: (roll: Double, pitch: Double, yaw: Double)) -> Self {
        var copy = self
        copy.origin = Origin(xyz: xyz, rpy: rpy)
        return copy
    }

    public func axis(_ axis: Axis) -> Self {
        var copy = self
        copy.axis = axis
        return copy
    }

    public func limit(lower: Double = 0, upper: Double = 0, effort: Double = 0, velocity: Double = 0) -> Self {
        var copy = self
        copy.limit = JointLimit(lower: lower, upper: upper, effort: effort, velocity: velocity)
        return copy
    }

    public func mimic(jointName: JointID, multiplier: Double = 1.0, offset: Double = 0.0) -> Self {
        var copy = self
        copy.mimic = Mimic(jointName: jointName, multiplier: multiplier, offset: offset)
        return copy
    }

    public func build() throws -> Joint {
        guard let parentLink else {
            throw RobotBuildError.jointBuilderMissingParent(id)
        }
        guard let childLink else {
            throw RobotBuildError.jointBuilderMissingChild(id)
        }

        return Joint(
            name: id.rawValue,
            type: type,
            parentLink: parentLink,
            childLink: childLink,
            origin: origin,
            axis: axis,
            limit: limit,
            mimic: mimic
        )
    }
}

public enum LinkContent: Sendable {
    case visual(Visual)
    case collision(Collision)
}

@resultBuilder
public enum LinkContentBuilder {
    public static func buildBlock(_ components: [LinkContent]...) -> [LinkContent] {
        components.flatMap { $0 }
    }

    public static func buildExpression(_ expression: Visual) -> [LinkContent] {
        [.visual(expression)]
    }

    public static func buildExpression(_ expression: Collision) -> [LinkContent] {
        [.collision(expression)]
    }

    public static func buildOptional(_ component: [LinkContent]?) -> [LinkContent] {
        component ?? []
    }

    public static func buildEither(first component: [LinkContent]) -> [LinkContent] {
        component
    }

    public static func buildEither(second component: [LinkContent]) -> [LinkContent] {
        component
    }

    public static func buildArray(_ components: [[LinkContent]]) -> [LinkContent] {
        components.flatMap { $0 }
    }
}

public extension Link {
    init(_ name: String) {
        self.init(name: name)
    }

    init(_ name: String, @LinkContentBuilder _ build: () -> [LinkContent]) {
        let content = build()
        let visuals = content.compactMap { item in
            if case .visual(let v) = item { return v }
            return nil
        }
        let collisions = content.compactMap { item in
            if case .collision(let c) = item { return c }
            return nil
        }
        self.init(name: name, visuals: visuals, collisions: collisions)
    }
}

public enum RobotElement: Sendable {
    case link(Link)
    case joint(Joint)
    case jointBuilder(JointBuilder)
}

@resultBuilder
public enum RobotBuilder {
    public static func buildBlock(_ components: [RobotElement]...) -> [RobotElement] {
        components.flatMap { $0 }
    }

    public static func buildExpression(_ expression: Link) -> [RobotElement] {
        [.link(expression)]
    }

    public static func buildExpression(_ expression: Joint) -> [RobotElement] {
        [.joint(expression)]
    }

    public static func buildExpression(_ expression: JointBuilder) -> [RobotElement] {
        [.jointBuilder(expression)]
    }

    public static func buildOptional(_ component: [RobotElement]?) -> [RobotElement] {
        component ?? []
    }

    public static func buildEither(first component: [RobotElement]) -> [RobotElement] {
        component
    }

    public static func buildEither(second component: [RobotElement]) -> [RobotElement] {
        component
    }

    public static func buildArray(_ components: [[RobotElement]]) -> [RobotElement] {
        components.flatMap { $0 }
    }
}

public extension RobotModel {
    init(name: String, @RobotBuilder _ build: () -> [RobotElement]) throws {
        let elements = build()

        var links: [Link] = []
        var joints: [Joint] = []

        for element in elements {
            switch element {
            case .link(let link):
                links.append(link)
            case .joint(let joint):
                joints.append(joint)
            case .jointBuilder(let builder):
                joints.append(try builder.build())
            }
        }

        // Validate uniqueness.
        var seenLinks = Set<LinkID>()
        seenLinks.reserveCapacity(links.count)
        for link in links {
            if !seenLinks.insert(link.id).inserted {
                throw RobotBuildError.duplicateLinkID(link.id)
            }
        }

        var seenJoints = Set<JointID>()
        seenJoints.reserveCapacity(joints.count)
        for joint in joints {
            if !seenJoints.insert(joint.id).inserted {
                throw RobotBuildError.duplicateJointID(joint.id)
            }
        }

        let linkIDs = seenLinks
        for joint in joints {
            if !linkIDs.contains(joint.parentLink) {
                throw RobotBuildError.unknownLinkReferenced(link: joint.parentLink, joint: joint.id)
            }
            if !linkIDs.contains(joint.childLink) {
                throw RobotBuildError.unknownLinkReferenced(link: joint.childLink, joint: joint.id)
            }
        }

        let childLinks = Set(joints.map(\.childLink))
        let rootCandidates = links.map(\.id).filter { !childLinks.contains($0) }

        guard !rootCandidates.isEmpty else {
            throw RobotBuildError.missingRootLink
        }
        guard rootCandidates.count == 1, let root = rootCandidates.first else {
            throw RobotBuildError.ambiguousRootLinks(rootCandidates)
        }

        self.init(name: name, links: links, joints: joints, rootLink: root)
    }
}

