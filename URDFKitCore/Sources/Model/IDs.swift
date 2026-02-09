import Foundation

public struct LinkID: Hashable, Sendable, Codable, ExpressibleByStringLiteral, LosslessStringConvertible, CustomStringConvertible {
    public let rawValue: String

    public init(rawValue: String) {
        self.rawValue = rawValue
    }

    public init(stringLiteral value: StringLiteralType) {
        self.rawValue = value
    }

    public init?(_ description: String) {
        self.rawValue = description
    }

    public var description: String { rawValue }
}

public struct JointID: Hashable, Sendable, Codable, ExpressibleByStringLiteral, LosslessStringConvertible, CustomStringConvertible {
    public let rawValue: String

    public init(rawValue: String) {
        self.rawValue = rawValue
    }

    public init(stringLiteral value: StringLiteralType) {
        self.rawValue = value
    }

    public init?(_ description: String) {
        self.rawValue = description
    }

    public var description: String { rawValue }
}
