# URDF Support Matrix

This document tracks which URDF tags and attributes are supported by URDFKit.

## Supported Tags

| Tag | Status | Notes |
|-----|--------|-------|
| `<robot>` | ✅ Supported | `name` attribute parsed |
| `<link>` | ✅ Supported | `name` required |
| `<joint>` | ✅ Supported | `name` + `type` required |
| `<visual>` | ✅ Supported | Optional `name` attribute |
| `<collision>` | ✅ Supported | Structure matches visual |
| `<geometry>` | ✅ Supported | Container for shape elements |
| `<box>` | ✅ Supported | `size` attribute (3 floats) |
| `<cylinder>` | ✅ Supported | `radius`, `length` |
| `<sphere>` | ✅ Supported | `radius` |
| `<mesh>` | ✅ Supported | `filename`, optional `scale` |
| `<origin>` | ✅ Supported | `xyz`, `rpy` |
| `<axis>` | ✅ Supported | `xyz` (unit vector) |
| `<limit>` | ✅ Supported | `lower`, `upper`, `effort`, `velocity` |
| `<material>` | ✅ Supported | `name`, with `<color>` and `<texture>` children |
| `<color>` | ✅ Supported | `rgba` (4 floats) |
| `<texture>` | ✅ Supported | `filename` |
| `<parent>` | ✅ Supported | `link` attribute |
| `<child>` | ✅ Supported | `link` attribute |
| `<mimic>` | ✅ Supported | `joint`, `multiplier`, `offset` |

## Joint Types

| Type | Status | Notes |
|------|--------|-------|
| `revolute` | ✅ Supported | Rotation around axis, with limits |
| `continuous` | ✅ Supported | Rotation around axis, no limits |
| `prismatic` | ✅ Supported | Translation along axis, with limits |
| `fixed` | ✅ Supported | No motion |
| `floating` | ⚠️ Parsed | Treated as identity (6-DOF not implemented) |
| `planar` | ⚠️ Parsed | Treated as identity (2-DOF not implemented) |

## Not Yet Supported

| Tag/Feature | Status |
|-------------|--------|
| `<transmission>` | ❌ Not yet |
| `<dynamics>` | ❌ Not yet |
| `<safety_controller>` | ❌ Not yet |
| `<calibration>` | ❌ Not yet |
| `<gazebo>` extensions | ❌ Not yet |
| `ros_control` tags | ❌ Not yet |
| `<inertial>` | ❌ Not yet |
| SDF format | ❌ Not yet |

## Mesh Formats

| Format | Status | Backend |
|--------|--------|---------|
| `.obj` | ✅ Supported | `URDFKitRender` (`ModelIOMeshImporter`, Apple Model I/O) |
| `.stl` | ✅ Supported | `URDFKitRender` (`ModelIOMeshImporter`, Apple Model I/O) |
| `.dae` | ⚠️ May work | Model I/O has partial COLLADA support |
| `.usdz` | ❌ Not yet | Requires separate RealityKit loader path |
| `.fbx` | ❌ Not yet | Would require Assimp or similar |

## URI Schemes

| Scheme | Status |
|--------|--------|
| Relative paths | ✅ Supported |
| `package://` | ✅ Supported (requires `packageMap` configuration) |
| `file://` | ✅ Supported |
| `http://` / `https://` | ❌ Not yet |
