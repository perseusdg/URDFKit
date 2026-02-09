import Testing
@testable import URDFKitCore

@Suite("ID Tests")
struct IDTests {
    @Test("LinkID rawValue and literal")
    func testLinkID() {
        let a = LinkID(rawValue: "base")
        let b: LinkID = "base"
        #expect(a == b)
        #expect(a.rawValue == "base")
        #expect(a.description == "base")
    }

    @Test("JointID rawValue and literal")
    func testJointID() {
        let a = JointID(rawValue: "j1")
        let b: JointID = "j1"
        #expect(a == b)
        #expect(a.rawValue == "j1")
        #expect(a.description == "j1")
    }
}

@Suite("Robot DSL Tests")
struct RobotDSLTests {
    @Test("Build RobotModel via DSL")
    func testBuildRobot() throws {
        let robot = try RobotModel(name: "MyBot") {
            Link("base")

            Link("arm") {
                Visual(geometry: .box(size: (x: 1, y: 0.1, z: 0.1)))
            }

            JointBuilder("j1", type: .revolute)
                .parent("base")
                .child("arm")
                .limit(lower: -1.0, upper: 1.0)
        }

        #expect(robot.name == "MyBot")
        #expect(robot.rootLink == "base")
        #expect(robot.links.count == 2)
        #expect(robot.joints.count == 1)
        #expect(robot.link(named: "arm")?.visuals.count == 1)
        #expect(robot.joint(named: "j1")?.parentLink == "base")
        #expect(robot.joint(named: "j1")?.childLink == "arm")
    }

    @Test("DSL root ambiguity throws")
    func testRootAmbiguityThrows() {
        #expect(throws: RobotBuildError.self) {
            _ = try RobotModel(name: "Bad") {
                Link("a")
                Link("b")
            }
        }
    }
}

