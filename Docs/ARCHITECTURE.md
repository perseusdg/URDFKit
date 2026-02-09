# URDFKit Architecture

## Module Dependency Graph

```
URDFKitCore (model + math + URDF parsing + assets)
    ↑
URDFKitRuntime (kinematics + geometry)
    ↑
URDFKitRender (RobotRuntime + scene description + mesh IO + Model I/O importer)
    ↑
URDFKitRealityKit (RealityKit renderers + umbrella exports)
```

## Key Design Rules

1. **No UI in libs**: No `SwiftUI`, `UIKit`, or `AppKit` imports in any `URDFKit*` library target.
2. **Only renderer adapters import RealityKit / MetalKit** (still no SwiftUI).
3. **Only `SampleApp/*` imports SwiftUI.**
4. **Products = options**: Each module is a separate SwiftPM product. App targets pick only the products they need.

## Module Responsibilities

| Module | Purpose |
|--------|---------|
| `URDFKitCore` | `RobotModel`, `Link`, `Joint`, `Transform3D`, `URDFParser`, `AssetResolver` |
| `URDFKitRuntime` | `JointIndex`, `MimicResolver`, `ForwardKinematics`, `MeshData`, primitives |
| `URDFKitRender` | `RobotRuntime`, `RobotSceneDescription`, `MeshLoader`, `MeshImporter`, `ModelIOMeshImporter` |
| `URDFKitRealityKit` | `RealityKitRobotRenderer`, `SampleBoxRobotRenderer` + convenience exports |

## SampleApp

- **Shared code** in `SampleApp/Shared/`: `RobotViewModel`, `JointControlsView`, `RendererToggle`, etc.
- **iOS target**: single-window SwiftUI + RealityKit view with split navigation.
- **visionOS target**: immersive-first — launches into `ImmersiveSpace`, minimal control window.
