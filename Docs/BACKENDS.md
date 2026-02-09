# Backends — "Options as Products"

URDFKit uses SwiftPM's multi-product model to let app developers pick exactly the modules they need,
similar to the MetalSplatter approach.

## How It Works

Each URDFKit module is a separate **SwiftPM product** (library or executable). Your app target declares
dependencies only on the products it needs.

## Available Products

### Core (Data Layer)
- **URDFKitCore** — Model + math + URDF parsing + asset resolution

### Runtime (Computation Layer)
- **URDFKitRuntime** — Kinematics (FK + mimic) + geometry primitives/mesh data

### Render (Render-Agnostic Layer)
- **URDFKitRender** — `RobotRuntime` + scene description + mesh IO + Model I/O importer

### RealityKit (Apple Platforms)
- **URDFKitRealityKit** — RealityKit renderers + convenience umbrella exports

### Tools
- **urdfkit-cli** — Command-line URDF validator/inspector

## Picking Backends in Your App

### Minimal (parse + kinematics only)
```swift
// In your Package.swift dependencies:
.product(name: "URDFKitCore", package: "URDFKit"),
.product(name: "URDFKitRuntime", package: "URDFKit"),
```

### Full RealityKit rendering
```swift
.product(name: "URDFKitRealityKit", package: "URDFKit")
```

### Custom mesh backend
If you implement your own `MeshImporter` (e.g., using Assimp):
```swift
.product(name: "URDFKitCore", package: "URDFKit"),
.product(name: "URDFKitRuntime", package: "URDFKit"),
.product(name: "URDFKitRender", package: "URDFKit"),
// Your own target that implements MeshImporter
```

## Adding New Backends

1. Create a new module folder (e.g., `URDFKitMeshIOAssimp/`)
2. Implement the `MeshImporter` protocol from `URDFKitRender`
3. Add the target and product to `Package.swift`
4. Users can then `import URDFKitMeshIOAssimp` and register your importer with `MeshLoader`
