// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using BepuPhysics;
using BepuPhysics.Collidables;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Places the heights of a terrain in the world. The heights come with their position and scale, so the placement of
/// the object does not matter. The data may be shared: moving a terrain makes a new shape for the same data.
/// </summary>
internal sealed class HeightfieldShape(HeightfieldData data, float originX, float originZ, float cellSize) : KernelShape<Heightfield>
{
    // Keeps the memory the simulation reads from alive for as long as the static exists.
    private readonly HeightfieldData _data = data;

    internal override TypedIndex Create(PhysicsWorld world, in ShapePlacement placement, out RigidPose pose)
    {
        pose = new RigidPose(new NVector3(originX, _data.OriginY, originZ));
        return world.Simulation.Shapes.Add(_data.CreateShape(cellSize));
    }

    internal override void Release(PhysicsWorld world, TypedIndex index) => world.Simulation.Shapes.Remove(index);
}
