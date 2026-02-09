import Foundation
import URDFKitCore
import URDFKitRuntime
import URDFKitRender

@main
enum URDFKitBench {
    static func main() throws {
        let args = Array(CommandLine.arguments.dropFirst())
        var iterationsParse = 500
        var iterationsFK = 5_000
        var iterationsScene = 2_000
        var urdfPath: String?

        var i = 0
        while i < args.count {
            switch args[i] {
            case "--parse":
                iterationsParse = Int(args[safe: i + 1] ?? "") ?? iterationsParse
                i += 2
            case "--fk":
                iterationsFK = Int(args[safe: i + 1] ?? "") ?? iterationsFK
                i += 2
            case "--scene":
                iterationsScene = Int(args[safe: i + 1] ?? "") ?? iterationsScene
                i += 2
            case "--urdf":
                urdfPath = args[safe: i + 1]
                i += 2
            case "--help", "-h":
                printHelpAndExit()
            default:
                i += 1
            }
        }

        let data: Data
        if let urdfPath {
            data = try Data(contentsOf: URL(fileURLWithPath: urdfPath))
        } else {
            data = embeddedURDF.data(using: .utf8)!
        }

        let parser = URDFParser()

        let parseTimes = try measure(iterations: iterationsParse) {
            _ = try parser.parse(data: data)
        }

        let robot = try parser.parse(data: data)
        let fk = try ForwardKinematics(robot: robot)
        let index = RobotModelIndex(robot: robot)
        let jointIndex = JointIndex(robot: robot)

        var positions: [Joint.ID: Double] = [:]
        positions.reserveCapacity(jointIndex.full.count)
        for jointID in jointIndex.full {
            positions[jointID] = 0.1
        }

        let fkTimes = try measure(iterations: iterationsFK) {
            _ = try fk.linkPoses(jointPositionsByID: positions)
        }

        let sceneTimes = measure(iterations: iterationsScene) {
            _ = buildSceneDescription(from: robot, index: index)
        }

        print("\nURDFKit Bench (macOS arm64 recommended)")
        if let urdfPath {
            print("URDF: \(urdfPath)")
        } else {
            print("URDF: embedded fixture")
        }
        print("")
        printStats(name: "Parse", times: parseTimes)
        printStats(name: "ForwardKinematics", times: fkTimes)
        printStats(name: "SceneBuild", times: sceneTimes)
    }

    private static func printHelpAndExit() -> Never {
        print(
            """
            urdfkit-bench

            Usage:
              urdfkit-bench [--urdf path] [--parse N] [--fk N] [--scene N]

            Defaults:
              --parse 500   --fk 5000   --scene 2000

            Notes:
              - Runs best on Apple Silicon (arm64).
              - Uses an embedded URDF if --urdf is not provided.
            """
        )
        exit(0)
    }

    private static func measure(iterations: Int, _ work: () throws -> Void) rethrows -> [Duration] {
        let clock = ContinuousClock()
        var times: [Duration] = []
        times.reserveCapacity(iterations)

        for _ in 0..<iterations {
            let start = clock.now
            try work()
            times.append(start.duration(to: clock.now))
        }

        return times
    }

    private static func printStats(name: String, times: [Duration]) {
        guard !times.isEmpty else { return }

        let sorted = times.sorted()
        let minVal = sorted.first!
        let medianVal = sorted[sorted.count / 2]
        let p95Val = sorted[Int(Double(sorted.count - 1) * 0.95)]

        print(
            String(
                format: "%-16@  min=%8.3f ms  med=%8.3f ms  p95=%8.3f ms  (n=%d)",
                name as NSString,
                toMilliseconds(minVal),
                toMilliseconds(medianVal),
                toMilliseconds(p95Val),
                times.count
            )
        )
    }

    private static func toMilliseconds(_ d: Duration) -> Double {
        let c = d.components
        return (Double(c.seconds) * 1_000.0) + (Double(c.attoseconds) / 1_000_000_000_000_000.0)
    }

    private static let embeddedURDF = """
    <robot name="bench_robot">
      <link name="base_link">
        <visual>
          <geometry><box size="0.1 0.1 0.1"/></geometry>
        </visual>
      </link>
      <link name="link1">
        <visual>
          <geometry><cylinder radius="0.05" length="0.5"/></geometry>
        </visual>
      </link>
      <link name="link2">
        <visual>
          <geometry><sphere radius="0.04"/></geometry>
        </visual>
      </link>
      <link name="link3">
        <visual>
          <geometry>
            <mesh filename="package://bench/meshes/link3.stl" scale="0.001 0.001 0.001"/>
          </geometry>
        </visual>
      </link>

      <joint name="joint1" type="revolute">
        <parent link="base_link"/>
        <child link="link1"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
        <limit lower="-1.57" upper="1.57" effort="10" velocity="1.0"/>
      </joint>
      <joint name="joint2" type="prismatic">
        <parent link="link1"/>
        <child link="link2"/>
        <origin xyz="0 0 0.5" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
        <limit lower="0" upper="0.2" effort="5" velocity="0.5"/>
      </joint>
      <joint name="joint3_mimic" type="revolute">
        <parent link="link2"/>
        <child link="link3"/>
        <origin xyz="0 0 0.2" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="5" velocity="0.5"/>
        <mimic joint="joint1" multiplier="2.0" offset="0.1"/>
      </joint>
    </robot>
    """
}

private extension Array where Element == String {
    subscript(safe index: Int) -> String? {
        guard indices.contains(index) else { return nil }
        return self[index]
    }
}
