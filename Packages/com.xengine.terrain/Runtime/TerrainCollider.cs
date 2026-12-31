// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using Jitter2.LinearMath;
using XEngine.Runtime;

using XEngine.Echo;
using XEngine.Vector;

namespace XEngine.Terrain;

/// <summary>
/// Provides physics collision for terrain using heightmap-based collision detection.
/// Samples height data directly from the TerrainData asset (no separate cache).
/// </summary>
[FormerlySerializedAs("XEngine.Runtime.TerrainCollider")]
[FormerlySerializedAs("TerrainCollider")]
[RequireComponent(typeof(TerrainComponent))]
[AddComponentMenu("Physics/Colliders/Terrain Collider")]
[ComponentIcon("\uf6fc")] // Mountain
public class TerrainCollider : MonoBehaviour, ITerrainHeightProvider
{
    private TerrainComponent _terrain;
    private TerrainHeightmapProxy _heightmapProxy;
    private TerrainCollisionFilter _collisionFilter;
    private bool _isRegistered;

    #region ITerrainHeightProvider forwards to the TerrainComponent

    public int Width => _terrain?.Data.Res?.HeightmapResolution ?? 0;
    public int Height => _terrain?.Data.Res?.HeightmapResolution ?? 0;

    public bool TryGetHeight(int x, int z, out float height)
    {
        height = 0;
        return _terrain != null && _terrain.TryGetHeight(x, z, out height);
    }

    public bool IsValidCell(int x, int z) => _terrain != null && _terrain.IsValidCell(x, z);

    public bool IsCellHole(int x, int z) => _terrain != null && _terrain.IsCellHole(x, z);

    public Float3 WorldOrigin => Transform.Position;

    public float WorldCellSize => _terrain?.WorldCellSize ?? 1f;

    #endregion

    public override void OnEnable()
    {
        base.OnEnable();

        _terrain = GetComponent<TerrainComponent>();
        if (_terrain == null)
        {
            Debug.LogError("TerrainCollider requires a TerrainComponent on the same GameObject.");
            Enabled = false;
            return;
        }

        RegisterWithPhysics();
    }

    public override void OnDisable()
    {
        base.OnDisable();
        UnregisterFromPhysics();
    }

    public override void OnValidate()
    {
        base.OnValidate();
        if (Enabled)
        {
            UnregisterFromPhysics();
            RegisterWithPhysics();
        }
    }

    private void RegisterWithPhysics()
    {
        if (_isRegistered || GameObject?.Scene?.Physics == null || _terrain == null)
            return;

        // Collider registration happens once: block-load the terrain data (prioritized) so a
        // transient null from async streaming doesn't leave the terrain without collision.
        _terrain.Data.EnsureLoaded();
        var terrainData = _terrain.Data.Res;
        if (terrainData == null) return;

        var physics = GameObject.Scene.Physics;

        Float3 terrainPos = Transform.Position;
        float terrainSize = terrainData.Size;
        float terrainHeight = terrainData.Height;

        // Terrain scale must reach the physics grid: cell size scales with world X/Z, sample
        // heights with world Y (upstream 8704b73cc — scale was silently ignored before).
        float cellSize = WorldCellSize;

        JVector terrainOrigin = new JVector(
            (float)terrainPos.X, (float)terrainPos.Y, (float)terrainPos.Z);

        // World-space AABB from transformed local corners
        Float3 localMin = new(0, -terrainHeight * 0.1f, 0);
        Float3 localMax = new(terrainSize, terrainHeight, terrainSize);
        Float3 wMin = new(float.MaxValue), wMax = new(float.MinValue);
        for (int i = 0; i < 8; i++)
        {
            Float3 corner = new(
                (i & 1) == 0 ? localMin.X : localMax.X,
                (i & 2) == 0 ? localMin.Y : localMax.Y,
                (i & 4) == 0 ? localMin.Z : localMax.Z);
            Float3 world = _terrain.TerrainToWorld(corner);
            wMin = new Float3(MathF.Min(wMin.X, world.X), MathF.Min(wMin.Y, world.Y), MathF.Min(wMin.Z, world.Z));
            wMax = new Float3(MathF.Max(wMax.X, world.X), MathF.Max(wMax.Y, world.Y), MathF.Max(wMax.Z, world.Z));
        }

        JBoundingBox boundingBox = new(
            new JVector((float)wMin.X, (float)wMin.Y, (float)wMin.Z),
            new JVector((float)wMax.X, (float)wMax.Y, (float)wMax.Z));

        _heightmapProxy = new TerrainHeightmapProxy(this, boundingBox, terrainOrigin, cellSize)
        {
            LayerIndex = GameObject.LayerIndex,
        };
        _collisionFilter = new TerrainCollisionFilter(physics.World, _heightmapProxy, this, terrainOrigin, cellSize);

        physics.RegisterTerrain(_heightmapProxy, _collisionFilter, this, terrainOrigin, cellSize);
        _isRegistered = true;
    }

    private void UnregisterFromPhysics()
    {
        if (!_isRegistered || GameObject?.Scene?.Physics == null)
            return;

        var physics = GameObject.Scene.Physics;
        physics.UnregisterTerrain(_heightmapProxy, _collisionFilter);

        _heightmapProxy = null;
        _collisionFilter = null;
        _isRegistered = false;
    }

    /// <summary>
    /// Gets the world-space height at the specified world position.
    /// </summary>
    public float GetWorldHeight(float worldX, float worldZ)
    {
        var data = _terrain?.Data.Res;
        if (data == null) return 0;

        Float3 localPos = Transform.InverseTransformPoint(new Float3(worldX, 0, worldZ));
        float u = (float)(localPos.X / data.Size);
        float v = (float)(localPos.Z / data.Size);

        return data.GetInterpolatedHeight(u, v) + (float)Transform.Position.Y;
    }
}
