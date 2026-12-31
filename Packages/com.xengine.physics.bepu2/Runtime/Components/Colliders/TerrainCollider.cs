// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics.Collidables;

using BepuUtilities;

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// Makes a terrain solid. Takes the heights from any component on the same object that implements
/// <see cref="ITerrainHeightProvider"/>, such as the one that draws the terrain, and is static geometry like every
/// collider without a rigidbody: with layer, material, trigger flag, events and queries.
/// </summary>
/// <remarks>
/// The surface is made of two triangles per cell of the height grid, split from the corner with the lowest X and Z to
/// the opposite one. It is solid below: rays only hit it from above, and a body that got into the ground is pushed out
/// at the top as long as some of it still reaches the surface. <see cref="Collider.Center"/>,
/// <see cref="Collider.Rotation"/> and the rotation of the object do not matter.
/// <para>
/// Terrains whose borders meet act like one: bodies cross the seam without noticing it, whatever the resolution of the
/// two. Where the next terrain starts more than a tenth of a body's size higher, its border is a wall.
/// </para>
/// <para>
/// The simulation works on a copy of the heights, 4.3 bytes per grid point. <b>Call <see cref="Refresh(int, int, int, int)"/>
/// after changing heights or holes</b>, then the change counts from the next step or query on. Without the call the
/// collider finds the change by itself, because it compares a part of the grid every frame: usually within a second
/// for up to 1025 x 1025 points, within half a minute for 4097 x 4097, and later for changes of single points. Heights
/// that arrive after the collider was enabled, a terrain that moves, and another size or resolution are noticed in the
/// next frame.
/// </para>
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Colliders/Terrain Collider")]
[LabelText("Terrain Collider (Bepu2)")]
[ComponentIcon("\uf6fc")] // Mountain
public sealed class TerrainCollider : Collider, ITerrainHeightProvider, IDeferredPhysicsObject
{
    /// <summary>
    /// Tiles of 16 x 16 cells in which the collider looks for edits per frame. Costs about 0.03 ms. One round takes 16
    /// frames with 513 x 513 points and 1024 frames with 4097 x 4097.
    /// </summary>
    private const int SearchedTilesPerFrame = 64;

    private struct Settings
    {
        public int Width, Depth;
        public float CellSize;
        public Float3 Origin;

        public static Settings Of(ITerrainHeightProvider source)
            => new() { Width = source.Width, Depth = source.Height, CellSize = source.WorldCellSize, Origin = source.WorldOrigin };

        public readonly bool IsValid => Width >= 2 && Depth >= 2 && CellSize > 0f && float.IsFinite(CellSize) && BepuMath.IsFinite(Origin.ToNumerics());

        public readonly bool Equals(in Settings other)
            => Width == other.Width && Depth == other.Depth && CellSize == other.CellSize && Origin.X == other.Origin.X && Origin.Y == other.Origin.Y && Origin.Z == other.Origin.Z;
    }

    private ITerrainHeightProvider? _source;
    private HeightfieldData? _data;
    private Settings _settings; // that the current shape was made with
    private bool _hasPendingRegion;
    private int _pendingMinX, _pendingMinZ, _pendingMaxX, _pendingMaxZ;

    private static readonly List<Rigidbody3D> s_wakening = [];

    /// <summary>
    /// The component the heights come from. When several have some, the one with the largest grid, and the first of
    /// those.
    /// </summary>
    private ITerrainHeightProvider? Source
    {
        get
        {
            if (_source is MonoBehaviour { IsDisposed: false } current && ReferenceEquals(current.GameObject, GameObject) && _source.Width >= 2)
                return _source;

            _source = null;
            List<MonoBehaviour> components = GameObject._components;
            for (int i = 0; i < components.Count; i++)
                if (components[i] is ITerrainHeightProvider candidate and not TerrainCollider && !components[i].IsDisposed
                    && (_source == null || candidate.Width > _source.Width))
                    _source = candidate;
            return _source;
        }
    }

    #region ITerrainHeightProvider forwards to the source

    /// <summary>Number of height samples along X, or 0 while there are none.</summary>
    public int Width => Source?.Width ?? 0;

    /// <summary>Number of height samples along Z, or 0 while there are none.</summary>
    public int Height => Source?.Height ?? 0;

    /// <inheritdoc/>
    public bool TryGetHeight(int x, int z, out float height)
    {
        height = 0f;
        return Source is { } source && source.TryGetHeight(x, z, out height);
    }

    /// <inheritdoc/>
    public bool IsValidCell(int x, int z) => Source is { } source && source.IsValidCell(x, z);

    /// <inheritdoc/>
    public bool IsCellHole(int x, int z) => Source is { } source && source.IsCellHole(x, z);

    /// <inheritdoc/>
    public Float3 WorldOrigin => Source?.WorldOrigin ?? Transform.Position;

    /// <inheritdoc/>
    public float WorldCellSize => Source?.WorldCellSize ?? 1f;

    #endregion

    /// <summary>
    /// World height of the surface that things collide with. Beside the terrain that of the nearest point on its
    /// border, in a hole that of the missing surface, and 0 while there is no terrain.
    /// </summary>
    public float GetWorldHeight(float worldX, float worldZ)
    {
        if (Source is not { } source) return 0f;
        Settings settings = Settings.Of(source);
        if (!settings.IsValid) return 0f;

        float gridX = Math.Clamp((worldX - settings.Origin.X) / settings.CellSize, 0f, settings.Width - 1);
        float gridZ = Math.Clamp((worldZ - settings.Origin.Z) / settings.CellSize, 0f, settings.Depth - 1);
        int x = Math.Min((int)gridX, settings.Width - 2), z = Math.Min((int)gridZ, settings.Depth - 2);
        gridX -= x;
        gridZ -= z;
        if (!source.TryGetHeight(x, z, out float corner) || !source.TryGetHeight(x + 1, z + 1, out float opposite)) return 0f;
        if (gridX >= gridZ)
            return source.TryGetHeight(x + 1, z, out float right) ? corner + gridX * (right - corner) + gridZ * (opposite - right) : 0f;
        return source.TryGetHeight(x, z + 1, out float left) ? corner + gridZ * (left - corner) + gridX * (opposite - left) : 0f;
    }

    public override void OnEnable()
    {
        base.OnEnable();
        _hasPendingRegion = false;
        if (Source == null)
            Debug.LogError($"[Physics] TerrainCollider on '{GameObject.Name}' needs a component that provides heights ({nameof(ITerrainHeightProvider)}), such as a terrain, on the same GameObject.");
    }

    public override void OnDisable()
    {
        base.OnDisable();
        _data = null;
    }

    public override void Update()
    {
        base.Update();
        if (!IsRegistered) return;

        ITerrainHeightProvider? source = Source;
        Settings settings = source == null ? default : Settings.Of(source);
        if (_data == null ? settings.IsValid : !settings.Equals(_settings))
        {
            MarkShapeChanged();
            return;
        }
        if (_data == null) return;

        HeightfieldEdit edit = HeightfieldEdit.None;
        _data.SearchEdits(source!, SearchedTilesPerFrame, ref edit);
        Apply(edit);
    }

    public override void OnValidate()
    {
        base.OnValidate();
        Refresh();
    }

    /// <summary>Takes over all heights and holes. The simulation has them at the next step or query.</summary>
    /// <remarks>
    /// Reads the whole grid, which takes a noticeable moment for a large terrain; give the changed region if you know it.
    /// </remarks>
    public void Refresh() => Refresh(0, 0, int.MaxValue, int.MaxValue);

    /// <summary>
    /// Takes over the heights and holes of a region. The simulation has them at the next step or query, and bodies that
    /// rest there wake up. Several calls in a row are carried out together.
    /// </summary>
    /// <param name="x">First changed grid point along X, in the numbering of <see cref="TryGetHeight"/>.</param>
    /// <param name="z">First changed grid point along Z.</param>
    /// <param name="width">Number of changed grid points along X.</param>
    /// <param name="depth">Number of changed grid points along Z.</param>
    public void Refresh(int x, int z, int width, int depth)
    {
        if (!IsRegistered || width <= 0 || depth <= 0) return;
        if (_data == null || (Source is { } source && !Settings.Of(source).Equals(_settings))) MarkShapeChanged();

        // An end beyond the grid is fine, one beyond the range of int is not.
        int maxX = (int)Math.Min((long)x + width - 1, int.MaxValue - 1), maxZ = (int)Math.Min((long)z + depth - 1, int.MaxValue - 1);
        if (_hasPendingRegion)
        {
            _pendingMinX = Math.Min(_pendingMinX, x);
            _pendingMinZ = Math.Min(_pendingMinZ, z);
            _pendingMaxX = Math.Max(_pendingMaxX, maxX);
            _pendingMaxZ = Math.Max(_pendingMaxZ, maxZ);
            return;
        }
        _hasPendingRegion = true;
        (_pendingMinX, _pendingMinZ, _pendingMaxX, _pendingMaxZ) = (x, z, maxX, maxZ);
        World!.Defer(this);
    }

    void IDeferredPhysicsObject.FlushDeferred(PhysicsWorld world)
    {
        if (!_hasPendingRegion || !IsRegistered) return;
        _hasPendingRegion = false;
        if (_data == null || Source is not { } source) return;

        HeightfieldEdit edit = HeightfieldEdit.None;
        _data.Update(source, _pendingMinX, _pendingMinZ, _pendingMaxX, _pendingMaxZ, ref edit);
        Apply(edit);
    }

    public override RigidBodyShape[]? CreateShapes()
    {
        ITerrainHeightProvider? source = Source;
        Settings settings = source == null ? default : Settings.Of(source);
        if (!settings.IsValid)
        {
            _data = null;
            return null;
        }

        if (_data == null || !_data.TryMoveTo(source!, settings.Origin.Y))
            _data = new HeightfieldData(source!, settings.Origin.Y);
        _settings = settings;
        return [new HeightfieldShape(_data, settings.Origin.X, settings.Origin.Z, settings.CellSize)];
    }

    /// <summary>
    /// The simulation reads the data directly, so what is left to do after a change is to tell the rest of it: the
    /// terrain may be higher or lower than before, and what slept on the changed part has to look again.
    /// </summary>
    private void Apply(in HeightfieldEdit edit)
    {
        if (edit.IsEmpty || Binding.Static.Value < 0) return;
        PhysicsWorld world = World!;
        world.Simulation.Statics.UpdateBounds(Binding.Static);

        // One cell around the changed points moved with them.
        float margin = 0.1f * _settings.CellSize;
        NVector3 origin = new(_settings.Origin.X, _data!.OriginY, _settings.Origin.Z);
        var region = new BoundingBox(
            origin + new NVector3((edit.MinX - 1) * _settings.CellSize, edit.Heights.Min - margin, (edit.MinZ - 1) * _settings.CellSize),
            origin + new NVector3((edit.MaxX + 1) * _settings.CellSize, edit.Heights.Max + margin, (edit.MaxZ + 1) * _settings.CellSize));
        var collector = new BodyCollector(world);
        world.Simulation.BroadPhase.GetOverlaps(region, world.Pool, ref collector);
        foreach (Rigidbody3D body in s_wakening) body.WakeUp();
        s_wakening.Clear();
    }

    // Waking a body changes the tree that is being searched, so they are collected first.
    private readonly struct BodyCollector(PhysicsWorld world) : IBreakableForEach<CollidableReference>
    {
        public bool LoopBody(CollidableReference collidable)
        {
            if (collidable.Mobility != CollidableMobility.Static && world.EntryOf(collidable) is { Exists: true } entry
                && entry.Resolve(0).Rigidbody is { } body)
                s_wakening.Add(body);
            return true;
        }
    }
}
