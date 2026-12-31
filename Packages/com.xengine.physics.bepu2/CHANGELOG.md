# Changelog

All notable changes to this package are documented here. Newest first.

## [0.1.0] - 2026-12-31

- First version, built on bepuphysics2 2.5.0-beta.24 (commit `29ed4668`). The local changes to it are listed in
  `ThirdParty/BepuPhysics2/PATCHES.md`.
- `Rigidbody3D`, box, sphere, capsule, cylinder, cone, mesh and terrain colliders, 17 joints and constraints,
  `CharacterController`, `WheelCollider` and `TriggerVolume`, with the names, members and serialized fields of the built-in
  physics, in the namespace `XEngine.Bepu2`.
- `Physics` and `PhysicsWorld` with rays, shape casts, overlaps and closest points. Collision and trigger callbacks through
  `PhysicsBehaviour`.
- Converter for selections, scenes, prefabs and whole projects, scripts included, in both directions.
- Scene view handles for all shapes and joints, an *Edit Physics* panel, a debugger panel and four debug overlays.
- Documentation with a comparison of both physics engines.
