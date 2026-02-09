import Testing
@testable import URDFKitCore

@Suite("RobotModel Tests")
struct RobotModelTests {
    @Test("Create simple robot model")
    func testCreateRobotModel() {
        let base = Link(name: "base_link")
        let child = Link(name: "child_link")
        let joint = Joint(
            name: "joint1",
            type: .revolute,
            parentLink: "base_link",
            childLink: "child_link",
            limit: JointLimit(lower: -1.57, upper: 1.57, effort: 10, velocity: 1)
        )
        let robot = RobotModel(
            name: "test_robot",
            links: [base, child],
            joints: [joint],
            rootLink: "base_link"
        )

        #expect(robot.name == "test_robot")
        #expect(robot.links.count == 2)
        #expect(robot.joints.count == 1)
        #expect(robot.rootLink == "base_link")
    }

    @Test("Link lookup by name")
    func testLinkLookup() {
        let robot = RobotModel(
            name: "r",
            links: [Link(name: "a"), Link(name: "b")],
            joints: [],
            rootLink: "a"
        )
        #expect(robot.link(named: "a") != nil)
        #expect(robot.link(named: "c") == nil)
    }

    @Test("Mimic joint")
    func testMimicJoint() {
        let mimic = Mimic(jointName: "driver_joint", multiplier: 2.0, offset: 0.1)
        let joint = Joint(
            name: "mimic_joint",
            type: .revolute,
            parentLink: "a",
            childLink: "b",
            mimic: mimic
        )
        #expect(joint.mimic?.jointName == "driver_joint")
        #expect(joint.mimic?.multiplier == 2.0)
        #expect(joint.mimic?.offset == 0.1)
    }

    @Test("Mesh reference")
    func testMeshRef() {
        let ref = MeshRef(uri: "package://robot/meshes/link.stl", scale: (x: 0.001, y: 0.001, z: 0.001))
        #expect(ref.uri == "package://robot/meshes/link.stl")
        #expect(ref.scale?.x == 0.001)
    }

    @Test("RobotModelIndex builds adjacency maps")
    func testRobotModelIndex() {
        let base = Link(name: "base")
        let a = Link(name: "a")
        let b = Link(name: "b")

        let j1 = Joint(name: "j1", type: .fixed, parentLink: "base", childLink: "a")
        let j2 = Joint(name: "j2", type: .revolute, parentLink: "a", childLink: "b")

        let robot = RobotModel(name: "r", links: [base, a, b], joints: [j1, j2], rootLink: "base")
        let index = robot.makeIndex()

        #expect(index.linkByID["a"]?.name == "a")
        #expect(index.jointByID["j2"]?.childLink == "b")
        #expect(index.childJointsByParent["base"]?.count == 1)
        #expect(index.childJointsByParent["a"]?.count == 1)
        #expect(index.parentJointByChild["a"]?.id == "j1")
        #expect(index.parentJointByChild["b"]?.id == "j2")
    }
}
