import Foundation
import ArgumentParser
import URDFKitCore
import URDFKitRuntime

private extension JointType {
    var degreesOfFreedom: Int {
        switch self {
        case .fixed:
            return 0
        case .revolute, .continuous, .prismatic:
            return 1
        case .planar:
            // URDF planar joints have 3 DOF (x, y, yaw) in the plane.
            return 3
        case .floating:
            return 6
        }
    }
}

@main
struct URDFKitCLI: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "urdfkit-cli",
        abstract: "URDFKit developer utility for URDF files.",
        subcommands: [Validate.self, Dump.self, ResolveMeshes.self]
    )
}

// MARK: - Validate

struct Validate: ParsableCommand {
    static let configuration = CommandConfiguration(
        abstract: "Parse a URDF file and print link/joint counts + mimic map."
    )

    @Argument(help: "Path to the URDF file.")
    var urdfPath: String

    func run() throws {
        let url = URL(fileURLWithPath: urdfPath)
        let parser = URDFParser()
        let robot = try parser.parse(url: url)

        print("✓ URDF parsed successfully")
        print("  Robot: \(robot.name)")
        print("  Links: \(robot.links.count)")
        print("  Joints: \(robot.joints.count)")
        print("  Root link: \(robot.rootLink)")

        let index = JointIndex(robot: robot)
        let jointByID = Dictionary(uniqueKeysWithValues: robot.joints.map { ($0.id, $0) })
        let independentJoints = index.independent.compactMap { jointByID[$0] }

        let independentMovableJoints = independentJoints.filter { $0.type.degreesOfFreedom > 0 }
        let independentDof = independentMovableJoints.reduce(0) { $0 + $1.type.degreesOfFreedom }
        let independentFixedCount = independentJoints.count - independentMovableJoints.count

        print("  Independent joints: \(independentJoints.count) (\(independentFixedCount) fixed, \(independentMovableJoints.count) movable)")
        print("  DOF (independent): \(independentDof)")
        print("  Mimic joints: \(index.mimicDependencies.count)")

        if !index.mimicDependencies.isEmpty {
            print("\n  Mimic map:")
            for (mimic, driver) in index.mimicDependencies {
                let params = index.mimicParameters[mimic]
                let mult = params?.multiplier ?? 1
                let offset = params?.offset ?? 0
                print("    \(mimic) → \(driver) (×\(mult) + \(offset))")
            }
        }

        // Validate mimic chain
        let resolver = MimicResolver(jointIndex: index)
        do {
            try resolver.validateMimicChain()
            print("\n  ✓ No mimic cycles detected")
        } catch {
            print("\n  ✗ Mimic chain error: \(error)")
        }
    }
}

// MARK: - Dump

struct Dump: ParsableCommand {
    static let configuration = CommandConfiguration(
        abstract: "Parse a URDF and emit a JSON summary."
    )

    @Argument(help: "Path to the URDF file.")
    var urdfPath: String

    func run() throws {
        let url = URL(fileURLWithPath: urdfPath)
        let parser = URDFParser()
        let robot = try parser.parse(url: url)

        // Build a simple JSON-compatible structure
        var result: [String: Any] = [
            "name": robot.name,
            "rootLink": robot.rootLink,
            "linkCount": robot.links.count,
            "jointCount": robot.joints.count,
        ]

        result["links"] = robot.links.map { link -> [String: Any] in
            [
                "name": link.name,
                "visualCount": link.visuals.count,
            ]
        }

        result["joints"] = robot.joints.map { joint -> [String: Any] in
            var j: [String: Any] = [
                "name": joint.name,
                "type": joint.type.rawValue,
                "parent": joint.parentLink,
                "child": joint.childLink,
            ]
            if let mimic = joint.mimic {
                j["mimic"] = [
                    "joint": mimic.jointName,
                    "multiplier": mimic.multiplier,
                    "offset": mimic.offset,
                ]
            }
            return j
        }

        let jsonData = try JSONSerialization.data(
            withJSONObject: result,
            options: [.prettyPrinted, .sortedKeys]
        )
        print(String(data: jsonData, encoding: .utf8)!)
    }
}

// MARK: - ResolveMeshes

struct ResolveMeshes: ParsableCommand {
    static let configuration = CommandConfiguration(
        commandName: "resolve-meshes",
        abstract: "List resolved mesh URLs and report missing files."
    )

    @Argument(help: "Path to the URDF file.")
    var urdfPath: String

    @Option(name: .long, help: "Package map entries as pkg=path (repeatable).")
    var packageMap: [String] = []

    func run() throws {
        let url = URL(fileURLWithPath: urdfPath)
        let parser = URDFParser()
        let robot = try parser.parse(url: url)

        // Build package map
        var pkgMap: [String: URL] = [:]
        for entry in packageMap {
            let parts = entry.split(separator: "=", maxSplits: 1)
            if parts.count == 2 {
                pkgMap[String(parts[0])] = URL(fileURLWithPath: String(parts[1]))
            }
        }

        let resolver = AssetResolver(
            baseURL: url.deletingLastPathComponent(),
            packageMap: pkgMap
        )

        let results = resolver.resolveAll(in: robot)

        if results.isEmpty {
            print("No mesh references found in URDF.")
            return
        }

        var foundCount = 0
        var missingCount = 0

        for result in results {
            switch result.result {
            case .success(let resolvedURL):
                let exists = FileManager.default.fileExists(atPath: resolvedURL.path)
                if exists {
                    print("  ✓ \(result.uri) → \(resolvedURL.path)")
                    foundCount += 1
                } else {
                    print("  ✗ \(result.uri) → \(resolvedURL.path) [MISSING]")
                    missingCount += 1
                }
            case .failure(let error):
                print("  ✗ \(result.uri) → ERROR: \(error)")
                missingCount += 1
            }
        }

        print("\nSummary: \(foundCount) found, \(missingCount) missing/errors")
    }
}
