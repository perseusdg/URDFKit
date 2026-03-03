import Testing
import simd
import URDFKitCore
import URDFKitRuntime
@testable import URDFKitIKPinocchio

@Suite("Pinocchio Realtime IK Tests")
struct PinocchioRealtimeIKSolverTests {
    private func simpleRobot() -> RobotModel {
        let links = [
            Link(name: "base"),
            Link(name: "arm"),
            Link(name: "ee"),
        ]

        let joints = [
            Joint(
                name: "joint1",
                type: .revolute,
                parentLink: "base",
                childLink: "arm",
                origin: Origin(xyz: (0, 0, 0), rpy: (0, 0, 0)),
                axis: Axis(x: 0, y: 0, z: 1),
                limit: JointLimit(lower: -.pi, upper: .pi, effort: 0, velocity: 2.0)
            ),
            Joint(
                name: "tool",
                type: .fixed,
                parentLink: "arm",
                childLink: "ee",
                origin: Origin(xyz: (0.5, 0, 0), rpy: (0, 0, 0))
            ),
        ]

        return RobotModel(name: "simple", links: links, joints: joints, rootLink: "base")
    }

    @Test("Solver reports fallback backend by default")
    func testFallbackMode() throws {
        let robot = simpleRobot()
        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1"]
        )

        let solver = try PinocchioRealtimeIKSolver(robot: robot, chain: chain)
        #expect(solver.backendMode == .swiftFallback)
    }

    @Test("Pinocchio solver output matches DLS fallback step")
    func testParityWithDLSStep() throws {
        let robot = simpleRobot()
        let chain = try IKChainBuilder.makeChain(
            robot: robot,
            rootLinkID: "base",
            endEffectorLinkID: "ee",
            preferredActiveJointIDs: ["joint1"]
        )

        let pinocchio = try PinocchioRealtimeIKSolver(robot: robot, chain: chain)
        let dls = try DampedLeastSquaresIKSolver(robot: robot, chain: chain)

        let target = IKTarget(
            pose: Transform3D(
                translation: SIMD3<Double>(0.2, 0.3, 0),
                rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
            )
        )

        let a = try pinocchio.solveStep(currentQ: [0], target: target, dt: 1.0 / 60.0)
        let b = try dls.solveStep(currentQ: [0], target: target, dt: 1.0 / 60.0)

        #expect(abs(a.nextQ[0] - b.nextQ[0]) < 1e-9)
    }
}
