// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Terrain;

/// <summary>
/// The terrain as a collision heightfield. <see cref="TerrainCollider"/> forwards to it and physics packages find it
/// as <see cref="ITerrainHeightProvider"/>, so every physics engine sees the same samples. Rotation is ignored and
/// the cells are square: their size follows the world X scale.
/// </summary>
public partial class TerrainComponent : ITerrainHeightProvider
{
    // The data collision has waited for. A failed load is not repeated, but other data is waited for again.
    private Guid _loadedForCollision;

    int ITerrainHeightProvider.Width
    {
        get
        {
            // Bodies would fall through a terrain whose data streams in later, so whoever asks first waits for it.
            if (_loadedForCollision != Data.AssetID)
            {
                _loadedForCollision = Data.AssetID;
                Data.EnsureLoaded();
            }
            return Data.Res?.HeightmapResolution ?? 0;
        }
    }

    int ITerrainHeightProvider.Height => Data.Res?.HeightmapResolution ?? 0;

    /// <inheritdoc/>
    public Float3 WorldOrigin => Transform.Position;

    /// <inheritdoc/>
    public float WorldCellSize
    {
        get
        {
            TerrainData? data = Data.Res;
            return data == null ? 1f : data.Size * MathF.Abs(Transform.LossyScale.X) / (data.HeightmapResolution - 1);
        }
    }

    /// <inheritdoc/>
    public bool TryGetHeight(int x, int z, out float height)
    {
        height = 0;
        TerrainData? data = Data.Res;
        if (data == null || data.Heights == null) return false;

        int res = data.HeightmapResolution;
        if (x < 0 || x >= res || z < 0 || z >= res) return false;

        // Height in terrain-local space, scaled by terrain height (16-bit storage), then by the
        // world Y scale so a scaled terrain samples the same heights as it renders (8704b73cc).
        float normalizedHeight = (float)data.Heights[z * res + x] / TerrainData.kMaxHeight;
        height = normalizedHeight * data.Height * MathF.Abs(Transform.LossyScale.Y) + Transform.Position.Y;
        return true;
    }

    /// <inheritdoc/>
    public bool IsValidCell(int x, int z)
    {
        int res = Data.Res?.HeightmapResolution ?? 0;
        return x >= 0 && x < res - 1 && z >= 0 && z < res - 1;
    }

    /// <inheritdoc/>
    public bool IsCellHole(int x, int z)
    {
        TerrainData? data = Data.Res;
        return data != null && data.IsCellHole(x, z);
    }
}
