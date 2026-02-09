import Testing
import simd
@testable import URDFKitCore

@Suite("Math Tests")
struct MathTests {
    let epsilon = 1e-10

    @Test("Identity transform")
    func testIdentity() {
        let t = Transform3D.identity
        #expect(t.translation == .zero)
        #expect(abs(t.rotation.real - 1.0) < epsilon)
    }

    @Test("RPY to quaternion roundtrip")
    func testRPYRoundtrip() {
        let roll = 0.3
        let pitch = 0.5
        let yaw = 0.7
        let q = rpyToQuaternion(roll: roll, pitch: pitch, yaw: yaw)
        let (r2, p2, y2) = quaternionToRPY(q)
        #expect(abs(r2 - roll) < epsilon)
        #expect(abs(p2 - pitch) < epsilon)
        #expect(abs(y2 - yaw) < epsilon)
    }

    @Test("Transform composition")
    func testComposition() {
        let t1 = Transform3D(
            translation: SIMD3<Double>(1, 0, 0),
            rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
        )
        let t2 = Transform3D(
            translation: SIMD3<Double>(0, 2, 0),
            rotation: simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
        )
        let composed = t1.composed(with: t2)
        #expect(abs(composed.translation.x - 1.0) < epsilon)
        #expect(abs(composed.translation.y - 2.0) < epsilon)
    }

    @Test("Transform inverse")
    func testInverse() {
        let t = Transform3D(
            translation: SIMD3<Double>(3, 4, 5),
            rotation: rpyToQuaternion(roll: 0.1, pitch: 0.2, yaw: 0.3)
        )
        let roundtrip = t.composed(with: t.inverse)
        #expect(abs(roundtrip.translation.x) < epsilon)
        #expect(abs(roundtrip.translation.y) < epsilon)
        #expect(abs(roundtrip.translation.z) < epsilon)
        #expect(abs(roundtrip.rotation.real - 1.0) < epsilon)
    }

    @Test("Axis-angle to quaternion")
    func testAxisAngle() {
        let q = axisAngleToQuaternion(axis: SIMD3<Double>(0, 0, 1), angle: Double.pi / 2)
        let expected = sin(Double.pi / 4)
        #expect(abs(q.imag.z - expected) < epsilon)
        #expect(abs(q.real - cos(Double.pi / 4)) < epsilon)
    }

    @Test("Matrix round-trip")
    func testMatrixRoundtrip() {
        let t = Transform3D(
            translation: SIMD3<Double>(1, 2, 3),
            rotation: rpyToQuaternion(roll: 0.5, pitch: -0.3, yaw: 1.0)
        )
        let t2 = Transform3D(matrix: t.matrix)
        #expect(abs(t2.translation.x - t.translation.x) < epsilon)
        #expect(abs(t2.translation.y - t.translation.y) < epsilon)
        #expect(abs(t2.translation.z - t.translation.z) < epsilon)
    }
}
