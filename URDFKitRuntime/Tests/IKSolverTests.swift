import Testing
import simd
@testable import URDFKitRuntime
import URDFKitCore

@Suite("IK Solver Tests")
struct IKSolverTests {
    private let epsilon = 1e-6

    private func planarRobot(joint2Upper: Double = .pi, velocityLimit: Double = 2.0) -> RobotModel {
        let links = [
            Link(name: "base"),
            Link(name: "link1"),
            Link(name: "link2"),
            Link(name: "ee"),
        ]

        let joints = [
            Joint(
                name: "joint1",
                type: .revolute,
                parentLink: "base",
                childLink: "link1",
                origin: Origin(xyz: (0, 0, 0), rpy: (0, 0, 0)),
                axis: Axis(x: 0, y: 0, z: 1),
                limit: JointLimit(lower: -.pi, upper: .pi, effort: 0, velocity: velocityLimit)
            ),
            Joint(
                name: "joint2",
                type: .revolute,
                parentLink: "link1",
                childLink: "link2",
                origin: Origin(xyz: (0.5, 0, 0), rpy: (0, 0, 0)),
                axis: Axis(x: 0, y: 0, z: 1),
                limit: JointLimit(lower: -joint2Upper, upper: joint2Upper, effort: 0, velocity: velocityLimit)
            ),
            Joint(
                name: "tool_fixed",
                type: .fixed,
                parentLink: "link2",
                childLink: "ee",
                origin: Origin(xyz: (0.5, 0, 0), rpy: (0, 0, 0))
            ),
        ]

        return RobotModel(name: "planar", links: links, joints: joints, rootLink: "base")
    }

    @Test("IKChainBuilder extracts active joints on path")
    func testChainBuilder() throws {
        let robot = planarRobot()
        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1", "joint2"],
            options: .visionOSRealtime
        )

        #expect(chain.activeJointIDs.count == 2)
        #expect(chain.activeJointIDs[0] == "joint1")
        #expect(chain.activeJointIDs[1] == "joint2")
        #expect(chain.positionLimits.count == 2)
    }

    @Test("DLS solver converges on reachable target")
    func testConvergenceReachableTarget() throws {
        let robot = planarRobot()
        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1", "joint2"]
        )

        let fk = try ForwardKinematics(robot: robot)
        let targetJointMap: [JointID: Double] = ["joint1": 0.65, "joint2": -0.40]
        let targetPose = try #require(fk.linkPoses(jointPositionsByID: targetJointMap)["ee"])

        let solver = try DampedLeastSquaresIKSolver(robot: robot, chain: chain, options: .visionOSRealtime)
        var q = [0.0, 0.0]

        for _ in 0..<120 {
            let step = try solver.solveStep(
                currentQ: q,
                target: IKTarget(pose: targetPose),
                dt: 1.0 / 60.0
            )
            q = step.nextQ
        }

        let solvedMap = try chain.makeJointMap(from: q)
        let solvedPose = try #require(fk.linkPoses(jointPositionsByID: solvedMap)["ee"])
        let positionError = simd_length(solvedPose.translation - targetPose.translation)
        let orientationError = abs(
            quaternionToRPY(solvedPose.rotation).yaw - quaternionToRPY(targetPose.rotation).yaw
        )

        #expect(positionError < 0.01)
        #expect(orientationError < 0.10)
    }

    @Test("Solver respects joint limits on aggressive targets")
    func testJointLimitEnforcement() throws {
        let robot = planarRobot(joint2Upper: 0.35)
        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1", "joint2"]
        )

        let solver = try DampedLeastSquaresIKSolver(robot: robot, chain: chain, options: .visionOSRealtime)
        var q = [0.0, 0.0]

        let aggressiveTarget = IKTarget(
            pose: Transform3D(
                translation: SIMD3<Double>(-0.25, 0.75, 0),
                rotation: simd_quatd(angle: .pi, axis: SIMD3<Double>(0, 0, 1))
            )
        )

        for _ in 0..<200 {
            q = try solver.solveStep(currentQ: q, target: aggressiveTarget, dt: 1.0 / 60.0).nextQ
        }

        #expect(q[1] <= 0.35 + epsilon)
        #expect(q[1] >= -0.35 - epsilon)
    }

    @Test("Solver output remains finite for unreachable targets")
    func testUnreachableTargetStability() throws {
        let robot = planarRobot()
        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1", "joint2"]
        )

        let solver = try DampedLeastSquaresIKSolver(robot: robot, chain: chain, options: .visionOSRealtime)
        var q = [0.0, 0.0]
        let unreachable = IKTarget(
            pose: Transform3D(
                translation: SIMD3<Double>(9, 9, 0),
                rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
            )
        )

        for _ in 0..<240 {
            q = try solver.solveStep(currentQ: q, target: unreachable, dt: 1.0 / 60.0).nextQ
        }

        #expect(q[0].isFinite)
        #expect(q[1].isFinite)
    }

    @Test("Velocity limit smoothing clamps first step")
    func testVelocitySmoothingClamp() throws {
        let robot = planarRobot(velocityLimit: 0.2)
        var options = IKSolverOptions.visionOSRealtime
        options.defaultJointVelocityLimit = 0.2
        options.defaultJointAccelerationLimit = 1.0

        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1", "joint2"],
            options: options
        )
        let solver = try DampedLeastSquaresIKSolver(robot: robot, chain: chain, options: options)

        let target = IKTarget(
            pose: Transform3D(
                translation: SIMD3<Double>(0, 1.0, 0),
                rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
            )
        )

        let dt = 0.01
        let next = try solver.solveStep(currentQ: [0, 0], target: target, dt: dt).nextQ

        #expect(abs(next[0]) <= 0.2 * dt + 1e-4)
        #expect(abs(next[1]) <= 0.2 * dt + 1e-4)
    }
}
