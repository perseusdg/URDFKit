import Testing
import Foundation
@testable import URDFKitRender
import URDFKitCore
import URDFKitRuntime

@Suite("RenderCore Tests")
struct RenderCoreTests {
    let epsilon = 1e-9

    func loadTestRobot() throws -> RobotModel {
        let url = Bundle.module.url(forResource: "runtime_test", withExtension: "urdf", subdirectory: "Fixtures")!
        return try URDFParser().parse(url: url)
    }

    func makeRuntime() throws -> RobotRuntime {
        let robot = try loadTestRobot()
        let resolver = AssetResolver(baseURL: URL(fileURLWithPath: "/tmp/"))
        let loader = MeshLoader(importers: [])
        return try RobotRuntime(robot: robot, assetResolver: resolver, meshLoader: loader)
    }

    @Test("RobotRuntime initializes with zero positions")
    func testRuntimeInit() throws {
        let runtime = try makeRuntime()
        let indep = runtime.currentIndependentPositions()
        #expect(indep["joint1"] == 0.0)
        #expect(indep.count == 1) // only joint1 is independent
    }

    @Test("Setting independent joint updates mimic")
    func testSetJointUpdatesmimic() throws {
        let runtime = try makeRuntime()
        runtime.setIndependentJoint("joint1", value: 1.0)

        let full = try runtime.currentFullJointPositions()
        #expect(full["joint1"] == 1.0)
        // joint2_mimic = 1.5 * 1.0 + 0.0 = 1.5
        #expect(abs((full["joint2_mimic"] ?? 0) - 1.5) < epsilon)
    }

    @Test("Link poses update with joint changes")
    func testLinkPosesUpdate() throws {
        let runtime = try makeRuntime()
        runtime.setIndependentJoint("joint1", value: 0.0)
        let poses1 = try runtime.currentLinkPoses()

        runtime.setIndependentJoint("joint1", value: 0.5)
        let poses2 = try runtime.currentLinkPoses()

        // link2 should be at a different pose after changing joint1
        let link2Pose1 = poses1["link2"]!
        let link2Pose2 = poses2["link2"]!
        // They should differ because joint2_mimic also changes
        let diff = abs(link2Pose1.rotation.real - link2Pose2.rotation.real)
        #expect(diff > 1e-6)
    }

    @Test("Scene description has correct structure")
    func testSceneDescription() throws {
        let runtime = try makeRuntime()
        let scene = runtime.sceneDescription()

        #expect(scene.rootNode.linkID == "base_link")
        #expect(scene.rootNode.children.count == 1)
        #expect(scene.rootNode.children.first?.linkID == "link1")
        #expect(scene.geometries.count == 3) // 3 links with visuals
    }

    @Test("Independent vs mimic joint lists")
    func testJointLists() throws {
        let runtime = try makeRuntime()
        #expect(runtime.independentJoints().count == 1)
        #expect(runtime.mimicJoints().count == 1)
        #expect(runtime.independentJoints().first?.name == "joint1")
        #expect(runtime.mimicJoints().first?.name == "joint2_mimic")
    }

    @Test("Bulk independent set and chain vector read")
    func testBulkSetAndVectorRead() throws {
        let runtime = try makeRuntime()
        runtime.setIndependentJoints(["joint1": 0.75])

        let chain = IKChain(
            rootLinkID: "base_link",
            endEffectorLinkID: "link2",
            activeJointIDs: ["joint1"],
            positionLimits: [nil],
            velocityLimits: [1.0],
            accelerationLimits: [1.0]
        )
        let vector = runtime.currentIndependentJointVector(for: chain)
        #expect(vector.count == 1)
        #expect(abs(vector[0] - 0.75) < epsilon)
    }
}
