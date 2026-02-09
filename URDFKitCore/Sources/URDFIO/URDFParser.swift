import Foundation

/// Parses URDF XML data into a `RobotModel`.
public struct URDFParser: Sendable {
    public init() {}

    /// Parse URDF from raw XML data.
    public func parse(data: Data, baseURL: URL? = nil) throws -> RobotModel {
        let delegate = URDFParserDelegate()
        let xmlParser = XMLParser(data: data)
        xmlParser.delegate = delegate
        xmlParser.shouldProcessNamespaces = false

        guard xmlParser.parse() else {
            if let error = delegate.parseError {
                throw error
            }
            throw URDFParseError.malformedXML(xmlParser.parserError?.localizedDescription ?? "Unknown parse error")
        }

        if let error = delegate.parseError {
            throw error
        }

        return try delegate.buildRobotModel()
    }

    /// Parse URDF from a file URL.
    public func parse(url: URL) throws -> RobotModel {
        let data = try Data(contentsOf: url)
        return try parse(data: data, baseURL: url.deletingLastPathComponent())
    }
}
