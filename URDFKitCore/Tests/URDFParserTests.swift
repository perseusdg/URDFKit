import Testing
import Foundation
@testable import URDFKitCore

@Suite("URDF Parser Tests")
struct URDFParserTests {
    let parser = URDFParser()

    func fixtureURL(_ name: String) -> URL {
        Bundle.module.url(forResource: name, withExtension: nil, subdirectory: "Fixtures")!
    }

    @Test("Parse simple URDF fixture")
    func testParseSimpleURDF() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        #expect(robot.name == "test_robot")
        #expect(robot.links.count == 4)
        #expect(robot.joints.count == 3)
        #expect(robot.rootLink == "base_link")
    }

    @Test("Parse links correctly")
    func testParseLinks() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        let baseLink = robot.link(named: "base_link")
        #expect(baseLink != nil)
        #expect(baseLink?.visuals.count == 1)

        // Check box geometry
        if case .box(let size) = baseLink?.visuals.first?.geometry {
            #expect(size.x == 0.1)
            #expect(size.y == 0.1)
            #expect(size.z == 0.1)
        } else {
            Issue.record("Expected box geometry")
        }
    }

    @Test("Parse joints correctly")
    func testParseJoints() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        let joint1 = robot.joint(named: "joint1")
        #expect(joint1 != nil)
        #expect(joint1?.type == .revolute)
        #expect(joint1?.parentLink == "base_link")
        #expect(joint1?.childLink == "link1")
        #expect(joint1?.limit?.lower == -1.57)
        #expect(joint1?.limit?.upper == 1.57)
    }

    @Test("Parse mimic joint")
    func testParseMimic() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        let mimicJoint = robot.joint(named: "joint3_mimic")
        #expect(mimicJoint != nil)
        #expect(mimicJoint?.mimic?.jointName == "joint1")
        #expect(mimicJoint?.mimic?.multiplier == 2.0)
        #expect(mimicJoint?.mimic?.offset == 0.1)
    }

    @Test("Parse mesh reference")
    func testParseMeshRef() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        let link3 = robot.link(named: "link3")
        if case .mesh(let ref) = link3?.visuals.first?.geometry {
            #expect(ref.uri == "package://test_robot/meshes/link3.stl")
            #expect(ref.scale?.x == 0.001)
        } else {
            Issue.record("Expected mesh geometry on link3")
        }
    }

    @Test("Parse material with global reference")
    func testParseMaterial() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        let baseLink = robot.link(named: "base_link")
        let mat = baseLink?.visuals.first?.material
        #expect(mat?.name == "blue")
        #expect(mat?.color?.b == 0.8)
    }

    @Test("Parse cylinder geometry")
    func testParseCylinder() throws {
        let url = fixtureURL("test_robot.urdf")
        let robot = try parser.parse(url: url)

        let link1 = robot.link(named: "link1")
        if case .cylinder(let radius, let length) = link1?.visuals.first?.geometry {
            #expect(radius == 0.05)
            #expect(length == 0.5)
        } else {
            Issue.record("Expected cylinder geometry on link1")
        }
    }

    @Test("Malformed XML throws")
    func testMalformedXML() throws {
        let badData = "<robot><link name='a'><visual><geometry></robot>".data(using: .utf8)!
        #expect(throws: (any Error).self) {
            try parser.parse(data: badData)
        }
    }

    @Test("Parse from data")
    func testParseFromData() throws {
        let xml = """
        <robot name="mini">
          <link name="base"/>
          <link name="arm"/>
          <joint name="j1" type="fixed">
            <parent link="base"/>
            <child link="arm"/>
          </joint>
        </robot>
        """
        let robot = try parser.parse(data: xml.data(using: .utf8)!)
        #expect(robot.name == "mini")
        #expect(robot.links.count == 2)
        #expect(robot.joints.count == 1)
        #expect(robot.rootLink == "base")
    }
}
