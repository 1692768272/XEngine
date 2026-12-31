// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

using XEngine.Runtime;
using XEngine.Runtime.Resources;

namespace XEngine.Bepu2;

public sealed partial class PhysicsWorld
{
    private sealed class BakeSlot
    {
        public BakedPhysicsMesh? Bake;
    }

    // Bakes end with their mesh. The mesh itself only has room for the built-in physics' bake.
    private static readonly ConditionalWeakTable<Mesh, BakeSlot> s_bakes = [];

    /// <summary>The meshes outlive a reload of the scripts, and with them the bakes would keep this assembly loaded.</summary>
    [OnAssemblyUnload]
    internal static void ForgetBakes() => s_bakes.Clear();

    /// <summary>
    /// Bake (or fetch the cached) collision data of a mesh. It is shared by every collider that uses the mesh and
    /// built again when the mesh's <see cref="Mesh.Version"/> changes.
    /// </summary>
    /// <remarks>
    /// Thread-safe and pure CPU work, so worker threads may call it to bake meshes ahead of time. Different meshes
    /// bake in parallel.
    /// </remarks>
    public static BakedPhysicsMesh BakeMesh(Mesh mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);

        BakeSlot slot = s_bakes.GetValue(mesh, static _ => new BakeSlot());
        lock (slot)
        {
            if (slot.Bake == null || slot.Bake.Version != mesh.Version)
                slot.Bake = BakedPhysicsMesh.Build(mesh);
            return slot.Bake;
        }
    }
}
