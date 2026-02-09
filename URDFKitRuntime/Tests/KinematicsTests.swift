import Testing
import Foundation
import simd
@testable import URDFKitRuntime
import URDFKitCore

@Suite("Kinematics Tests")
struct KinematicsTests {
    let epsilon = 1e-9

    func loadTestRobot() throws -> RobotModel {
        let url = Bundle.module.url(forResource: "test_robot", withExtension: "urdf", subdirectory: "Fixtures")!
        return try URDFParser().parse(url: url)
    }

    @Test("JointIndex separates independent and mimic joints")
    func testJointIndex() throws {
        let robot = try loadTestRobot()
        let index = JointIndex(robot: robot)

        #expect(index.independent.count == 2) // joint1, joint2
        #expect(index.full.count == 3)
        #expect(index.mimicDependencies["joint3_mimic"] == "joint1")
    }

    @Test("MimicResolver expands correctly")
    func testMimicExpansion() throws {
        let robot = try loadTestRobot()
        let resolver = MimicResolver(robot: robot)

        // Validate no cycles
        try resolver.validateMimicChain()

        // Set joint1 = 0.5, joint2 = 0.3
        let independent: [Joint.ID: Double] = ["joint1": 0.5, "joint2": 0.3]
        let full = try resolver.expand(independent: independent)

        #expect(full["joint1"] == 0.5)
        #expect(full["joint2"] == 0.3)
        // joint3_mimic = 2.0 * 0.5 + 0.1 = 1.1
        #expect(abs((full["joint3_mimic"] ?? 0) - 1.1) < epsilon)
    }

    @Test("MimicResolver with zero driver")
    func testMimicZeroDriver() throws {
        let robot = try loadTestRobot()
        let resolver = MimicResolver(robot: robot)

        let independent: [Joint.ID: Double] = ["joint1": 0.0, "joint2": 0.0]
        let full = try resolver.expand(independent: independent)

        // joint3_mimic = 2.0 * 0.0 + 0.1 = 0.1
        #expect(abs((full["joint3_mimic"] ?? 0) - 0.1) < epsilon)
    }

    @Test("ForwardKinematics produces poses for all links")
    func testFKAllLinks() throws {
        let robot = try loadTestRobot()
        let fk = try ForwardKinematics(robot: robot)

        let positions: [Joint.ID: Double] = ["joint1": 0, "joint2": 0, "joint3_mimic": 0]
        let poses = try fk.linkPoses(jointPositionsByID: positions)

        #expect(poses.count == 4) // base_link, link1, link2, link3
        #expect(poses["base_link"] != nil)
        #expect(poses["link1"] != nil)
        #expect(poses["link2"] != nil)
        #expect(poses["link3"] != nil)
    }

    @Test("FK base_link is at identity")
    func testFKRoot() throws {
        let robot = try loadTestRobot()
        let fk = try ForwardKinematics(robot: robot)

        let positions: [Joint.ID: Double] = ["joint1": 0, "joint2": 0, "joint3_mimic": 0]
        let poses = try fk.linkPoses(jointPositionsByID: positions)

        let basePose = poses["base_link"]!
        #expect(abs(basePose.translation.x) < epsilon)
        #expect(abs(basePose.translation.y) < epsilon)
        #expect(abs(basePose.translation.z) < epsilon)
    }

    @Test("FK two-link chain with zero positions")
    func testFKTwoLinkZero() throws {
        let robot = try loadTestRobot()
        let fk = try ForwardKinematics(robot: robot)

        let positions: [Joint.ID: Double] = ["joint1": 0, "joint2": 0, "joint3_mimic": 0]
        let poses = try fk.linkPoses(jointPositionsByID: positions)

        // link1 should be at joint1 origin: (0, 0, 0.1)
        let link1Pose = poses["link1"]!
        #expect(abs(link1Pose.translation.x) < epsilon)
        #expect(abs(link1Pose.translation.y) < epsilon)
        #expect(abs(link1Pose.translation.z - 0.1) < epsilon)

        // link2 should be at (0, 0, 0.1 + 0.5) = (0, 0, 0.6)
        let link2Pose = poses["link2"]!
        #expect(abs(link2Pose.translation.x) < epsilon)
        #expect(abs(link2Pose.translation.y) < epsilon)
        #expect(abs(link2Pose.translation.z - 0.6) < epsilon)
    }

    @Test("FK with revolute rotation")
    func testFKWithRotation() throws {
        let robot = try loadTestRobot()
        let fk = try ForwardKinematics(robot: robot)

        // Rotate joint1 by pi/2 around Z
        let positions: [Joint.ID: Double] = ["joint1": .pi / 2, "joint2": 0, "joint3_mimic": 0]
        let poses = try fk.linkPoses(jointPositionsByID: positions)

        // link1 is at joint1 origin (0,0,0.1) then rotated around Z
        // The translation is the joint origin, not affected by rotation (joint frame = origin then rotate)
        let link1Pose = poses["link1"]!
        #expect(abs(link1Pose.translation.z - 0.1) < epsilon)

        // link2 is at link1 frame + joint2 origin (0,0,0.5)
        // After rotating joint1 by pi/2 around Z, the Z axis of link1 frame still points up
        // (since rotation is around Z), so joint2 origin (0,0,0.5) in link1 frame is still (0,0,0.5) in world
        // but rotated around Z: x' = 0*cos - 0*sin = 0, y' = 0*sin + 0*cos = 0
        let link2Pose = poses["link2"]!
        #expect(abs(link2Pose.translation.z - 0.6) < epsilon)
    }

    @Test("Mimic cycle detection")
    func testMimicCycleDetection() throws {
        // Create a robot with a cyclic mimic chain
        let links = [
            Link(name: "a"),
            Link(name: "b"),
            Link(name: "c"),
        ]
        let joints = [
            Joint(name: "j1", type: .revolute, parentLink: "a", childLink: "b",
                  mimic: Mimic(jointName: "j2")),
            Joint(name: "j2", type: .revolute, parentLink: "b", childLink: "c",
                  mimic: Mimic(jointName: "j1")),
        ]
        let robot = RobotModel(name: "cyclic", links: links, joints: joints, rootLink: "a")
        let resolver = MimicResolver(robot: robot)

        #expect(throws: MimicError.self) {
            try resolver.validateMimicChain()
        }
    }
}
