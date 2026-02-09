import Foundation

/// Errors that can occur during URDF parsing.
public enum URDFParseError: Error, Sendable, CustomStringConvertible {
    case malformedXML(String)
    case missingRequiredAttribute(element: String, attribute: String)
    case unknownLink(String)
    case unknownJoint(String)
    case unsupportedFeature(String)
    case missingElement(parent: String, child: String)

    public var description: String {
        switch self {
        case .malformedXML(let detail):
            return "Malformed XML: \(detail)"
        case .missingRequiredAttribute(let element, let attribute):
            return "Missing required attribute '\(attribute)' on <\(element)>"
        case .unknownLink(let name):
            return "Unknown link: '\(name)'"
        case .unknownJoint(let name):
            return "Unknown joint: '\(name)'"
        case .unsupportedFeature(let feature):
            return "Unsupported feature: \(feature)"
        case .missingElement(let parent, let child):
            return "Missing required element <\(child)> in <\(parent)>"
        }
    }
}
