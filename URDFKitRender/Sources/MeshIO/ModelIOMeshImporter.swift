import Foundation
import ModelIO
import simd
import URDFKitRuntime

/// Mesh importer using Apple's Model I/O framework for .obj and .stl files.
public struct ModelIOMeshImporter: MeshImporter {
    public init() {}

    public func canLoad(fileExtension: String) -> Bool {
        let ext = fileExtension.lowercased()
        return ext == "obj" || ext == "stl"
    }

    public func load(url: URL) async throws -> MeshData {
        // Model I/O is not Sendable-safe, so do the work on the current context
        let asset = MDLAsset(url: url)

        guard asset.count > 0 else {
            throw MeshLoadError.emptyMesh(url)
        }

        var allPositions: [SIMD3<Float>] = []
        var allNormals: [SIMD3<Float>] = []
        var allUVs: [SIMD2<Float>] = []
        var allIndices: [UInt32] = []
        var hasNormals = false
        var hasUVs = false

        for i in 0..<asset.count {
            guard let object = asset.object(at: i) as? MDLMesh else { continue }
            try extractMesh(
                object,
                positions: &allPositions,
                normals: &allNormals,
                uvs: &allUVs,
                indices: &allIndices,
                hasNormals: &hasNormals,
                hasUVs: &hasUVs
            )
        }

        guard !allPositions.isEmpty else {
            throw MeshLoadError.emptyMesh(url)
        }

        return MeshData(
            positions: allPositions,
            normals: hasNormals ? allNormals : nil,
            uvs: hasUVs ? allUVs : nil,
            indices: allIndices
        )
    }

    /// Returns the buffer map, raw pointer, and stride for a given buffer index, or nil if invalid.
    private func bufferInfo(
        _ mdlMesh: MDLMesh,
        descriptor: MDLVertexDescriptor,
        bufferIndex: Int
    ) -> (map: MDLMeshBufferMap, ptr: UnsafeRawPointer, stride: Int)? {
        let buffers = mdlMesh.vertexBuffers
        guard bufferIndex < buffers.count else { return nil }
        let layouts = descriptor.layouts as! [MDLVertexBufferLayout]
        guard bufferIndex < layouts.count else { return nil }
        let stride = layouts[bufferIndex].stride
        guard stride > 0 else { return nil }
        let buffer = buffers[bufferIndex]
        guard buffer.length >= mdlMesh.vertexCount * stride else { return nil }
        let map = buffer.map()
        return (map, UnsafeRawPointer(map.bytes), stride)
    }

    private func extractMesh(
        _ mdlMesh: MDLMesh,
        positions: inout [SIMD3<Float>],
        normals: inout [SIMD3<Float>],
        uvs: inout [SIMD2<Float>],
        indices: inout [UInt32],
        hasNormals: inout Bool,
        hasUVs: inout Bool
    ) throws {
        // Generate normals if needed
        mdlMesh.addNormals(withAttributeNamed: MDLVertexAttributeNormal, creaseThreshold: 0.5)

        let vertexCount = mdlMesh.vertexCount
        guard vertexCount > 0 else { return }

        let descriptor = mdlMesh.vertexDescriptor
        let baseVertexOffset = UInt32(positions.count)

        // Extract vertex attributes from descriptor
        let positionAttr = descriptor.attributeNamed(MDLVertexAttributePosition)
        let normalAttr = descriptor.attributeNamed(MDLVertexAttributeNormal)
        let uvAttr = descriptor.attributeNamed(MDLVertexAttributeTextureCoordinate)

        // Resolve per-attribute buffer info (attributes may live in different buffers after addNormals)
        let posInfo: (map: MDLMeshBufferMap, ptr: UnsafeRawPointer, stride: Int)?
        if let attr = positionAttr {
            posInfo = bufferInfo(mdlMesh, descriptor: descriptor, bufferIndex: attr.bufferIndex)
        } else { posInfo = nil }

        let normInfo: (map: MDLMeshBufferMap, ptr: UnsafeRawPointer, stride: Int)?
        if let attr = normalAttr {
            normInfo = bufferInfo(mdlMesh, descriptor: descriptor, bufferIndex: attr.bufferIndex)
        } else { normInfo = nil }

        let uvInfo: (map: MDLMeshBufferMap, ptr: UnsafeRawPointer, stride: Int)?
        if let attr = uvAttr {
            uvInfo = bufferInfo(mdlMesh, descriptor: descriptor, bufferIndex: attr.bufferIndex)
        } else { uvInfo = nil }

        guard posInfo != nil else { return }

        for v in 0..<vertexCount {
            // Position
            if let posAttr = positionAttr, let info = posInfo,
               posAttr.offset + MemoryLayout<Float>.size * 3 <= info.stride {
                let posPtr = info.ptr.advanced(by: v * info.stride + posAttr.offset)
                    .assumingMemoryBound(to: Float.self)
                positions.append(SIMD3<Float>(posPtr[0], posPtr[1], posPtr[2]))
            }

            // Normal
            if let nAttr = normalAttr, let info = normInfo,
               nAttr.offset + MemoryLayout<Float>.size * 3 <= info.stride {
                let nPtr = info.ptr.advanced(by: v * info.stride + nAttr.offset)
                    .assumingMemoryBound(to: Float.self)
                normals.append(SIMD3<Float>(nPtr[0], nPtr[1], nPtr[2]))
                hasNormals = true
            } else {
                normals.append(SIMD3<Float>(0, 1, 0))
            }

            // UV
            if let uvA = uvAttr, let info = uvInfo,
               uvA.offset + MemoryLayout<Float>.size * 2 <= info.stride {
                let uvPtr = info.ptr.advanced(by: v * info.stride + uvA.offset)
                    .assumingMemoryBound(to: Float.self)
                uvs.append(SIMD2<Float>(uvPtr[0], uvPtr[1]))
                hasUVs = true
            } else {
                uvs.append(SIMD2<Float>(0, 0))
            }
        }

        // Extract indices from submeshes
        for submesh in mdlMesh.submeshes as? [MDLSubmesh] ?? [] {
            let indexBuffer = submesh.indexBuffer
            let indexCount = submesh.indexCount
            let indexMap = indexBuffer.map()
            let indexPtr = indexMap.bytes

            switch submesh.indexType {
            case .uInt16:
                let ptr = indexPtr.assumingMemoryBound(to: UInt16.self)
                for i in 0..<indexCount {
                    indices.append(baseVertexOffset + UInt32(ptr[i]))
                }
            case .uInt32:
                let ptr = indexPtr.assumingMemoryBound(to: UInt32.self)
                for i in 0..<indexCount {
                    indices.append(baseVertexOffset + ptr[i])
                }
            case .uInt8:
                let ptr = indexPtr.assumingMemoryBound(to: UInt8.self)
                for i in 0..<indexCount {
                    indices.append(baseVertexOffset + UInt32(ptr[i]))
                }
            default:
                break
            }
        }
    }
}
