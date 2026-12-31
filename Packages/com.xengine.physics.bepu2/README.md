# Bepu Physics 2 (com.xengine.physics.bepu2)

[bepuphysics2](https://github.com/bepu/bepuphysics2) as a second 3D physics engine for XEngine: rigidbodies, colliders,
joints, character controller, wheels, triggers, terrain, queries and callbacks. The components have the same names and
members as the built-in physics (`Rigidbody3D`, `BoxCollider`, `HingeJoint`, ...) and live in the namespace
`XEngine.Bepu2`. The built-in physics stays available. A project can use either one, or both.

## Install

Optional official package. Install it from `Window / Package Management / Package Manager`, or add it to
`Packages/manifest.json`:

```json
{ "dependencies": { "com.xengine.physics.bepu2": "0.1.0" } }
```

## Switch a project

1. Commit your project, then open `Tools > Physics (Bepu2) > Convert...` and pick *Built-in to Bepu2* and *Whole project*.
2. Press **Check** and read the report. It lists what will change and what needs work by hand.
3. Press **Convert to Bepu2**. The same window converts back.

Scripts stay as they are. The report lists the few places that need a change, such as `scene.Physics`, which becomes
`Physics.World` or `PhysicsWorld.Of(scene)`.

## Documentation

- [Manual](Documentation~/index.md): switching, examples, settings, performance, limits, debugging
- [Comparison with the built-in physics](Documentation~/comparison.md)
- [Vendored bepuphysics2 sources and patches](ThirdParty/BepuPhysics2/README.md)

## License

The code of the package: MIT. `ThirdParty/BepuPhysics2/`: Apache-2.0. See [LICENSE.md](LICENSE.md) and
[THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
