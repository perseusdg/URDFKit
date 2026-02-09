import Testing
@testable import URDFKitRealityKit

@Suite("RealityKit Tests")
struct RealityKitTests {
    @Test("Renderers can be instantiated")
    func testRendererInit() {
        _ = RealityKitRobotRenderer()
        _ = SampleBoxRobotRenderer()
    }
}

