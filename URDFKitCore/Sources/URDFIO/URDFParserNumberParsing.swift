enum URDFParserNumberParsing {
    struct TokenIterator {
        private let string: String
        private var index: String.Index

        init(_ string: String) {
            self.string = string
            self.index = string.startIndex
        }

        mutating func nextDouble() -> Double? {
            skipWhitespace()
            guard index < string.endIndex else { return nil }

            let start = index
            while index < string.endIndex, !string[index].isWhitespace {
                index = string.index(after: index)
            }

            return Double(string[start..<index])
        }

        mutating func isAtEndAfterSkippingWhitespace() -> Bool {
            skipWhitespace()
            return index >= string.endIndex
        }

        private mutating func skipWhitespace() {
            while index < string.endIndex, string[index].isWhitespace {
                index = string.index(after: index)
            }
        }
    }

    static func parse3(_ str: String) -> (Double, Double, Double)? {
        var it = TokenIterator(str)
        guard let a = it.nextDouble(),
              let b = it.nextDouble(),
              let c = it.nextDouble(),
              it.isAtEndAfterSkippingWhitespace()
        else { return nil }
        return (a, b, c)
    }

    static func parse4(_ str: String) -> (Double, Double, Double, Double)? {
        var it = TokenIterator(str)
        guard let a = it.nextDouble(),
              let b = it.nextDouble(),
              let c = it.nextDouble(),
              let d = it.nextDouble(),
              it.isAtEndAfterSkippingWhitespace()
        else { return nil }
        return (a, b, c, d)
    }
}

