// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

using XEngine.Runtime;

namespace XEngine.Bepu2;

/// <summary>Lowest and highest value of something. Empty while <see cref="Min"/> is larger than <see cref="Max"/>.</summary>
internal struct HeightRange
{
    public float Min, Max;

    public static HeightRange Empty => new() { Min = float.MaxValue, Max = float.MinValue };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Include(float value)
    {
        // Comparisons instead of MathF.Min: a missing height is NaN and must not count.
        if (value < Min) Min = value;
        if (value > Max) Max = value;
    }

    public void Include(in HeightRange other)
    {
        Min = MathF.Min(Min, other.Min);
        Max = MathF.Max(Max, other.Max);
    }
}

/// <summary>What an update of a <see cref="HeightfieldData"/> changed, in grid points and heights.</summary>
internal struct HeightfieldEdit
{
    public int MinX, MinZ, MaxX, MaxZ;

    /// <summary>All heights that the surface had before and has now around the changed points.</summary>
    public HeightRange Heights;

    public readonly bool IsEmpty => MinX > MaxX;

    public static HeightfieldEdit None => new() { MinX = int.MaxValue, MinZ = int.MaxValue, MaxX = -1, MaxZ = -1, Heights = HeightRange.Empty };

    public void Include(int x, int z)
    {
        MinX = Math.Min(MinX, x);
        MinZ = Math.Min(MinZ, z);
        MaxX = Math.Max(MaxX, x);
        MaxZ = Math.Max(MaxZ, z);
    }

    public void Include(in HeightfieldEdit other)
    {
        if (other.IsEmpty) return;
        Include(other.MinX, other.MinZ);
        Include(other.MaxX, other.MaxZ);
        Heights.Include(other.Heights);
    }
}

/// <summary>
/// The copy of a terrain's heights that the simulation reads. It lives in managed arrays that never move: worker
/// threads get plain pointers, and the memory goes away by itself when neither the collider nor a world uses it.
/// </summary>
/// <remarks>
/// Besides the heights there is one bit per cell for holes and the height range of every tile of
/// <see cref="TileSize"/> x <see cref="TileSize"/> cells, which lets rays and shape casts skip tiles they pass above.
/// Together about 4.3 bytes per grid point.
/// </remarks>
internal sealed unsafe class HeightfieldData
{
    public const int TileShift = 4;
    public const int TileSize = 1 << TileShift;

    /// <summary>Grid points along X and Z.</summary>
    public readonly int Width, Depth;

    private readonly int _cellsX, _cellsZ, _tilesX, _tilesZ, _holeStride;
    private readonly float[] _heights;
    private readonly uint[] _holes;
    private readonly HeightRange[] _tiles; // and one more for the whole terrain
    private float _originY;

    private int _nextTile;
    private uint _round;
    private int[]? _visits;
    private int _visit;
    private static readonly Stack<int> s_edited = new();

    /// <param name="source">Where the heights come from.</param>
    /// <param name="originY">World height of the static that uses the data. Heights are stored relative to it.</param>
    public HeightfieldData(ITerrainHeightProvider source, float originY)
    {
        Width = source.Width;
        Depth = source.Height;
        _cellsX = Width - 1;
        _cellsZ = Depth - 1;
        _tilesX = (_cellsX + TileSize - 1) >> TileShift;
        _tilesZ = (_cellsZ + TileSize - 1) >> TileShift;
        _holeStride = (_cellsX + 31) >> 5;
        _originY = originY;
        _heights = GC.AllocateUninitializedArray<float>(checked(Width * Depth), pinned: true);
        _holes = GC.AllocateArray<uint>(_holeStride * _cellsZ, pinned: true);
        _tiles = GC.AllocateUninitializedArray<HeightRange>(_tilesX * _tilesZ + 1, pinned: true);

        for (int z = 0, i = 0; z < Depth; z++)
            for (int x = 0; x < Width; x++, i++)
                _heights[i] = Read(source, x, z);
        for (int z = 0; z < _cellsZ; z++)
            for (int x = 0; x < _cellsX; x++)
                if (IsMissing(source, x, z))
                    _holes[z * _holeStride + (x >> 5)] |= 1u << x;
        UpdateTiles(0, 0, _tilesX - 1, _tilesZ - 1);
    }

    /// <summary>World height that stored heights are relative to.</summary>
    public float OriginY => _originY;

    /// <summary>The shape that reads this data. Must not outlive it.</summary>
    public Heightfield CreateShape(float cellSize)
        => new(Pointer(_heights), Pointer(_holes), Pointer(_tiles), Width, Depth, cellSize);

    private static T* Pointer<T>(T[] array) where T : unmanaged => (T*)Marshal.UnsafeAddrOfPinnedArrayElement(array, 0);

    private float Read(ITerrainHeightProvider source, int x, int z)
        => source.TryGetHeight(x, z, out float height) && float.IsFinite(height) ? height - _originY : float.NaN;

    private bool IsMissing(ITerrainHeightProvider source, int x, int z)
    {
        int i = z * Width + x;
        return float.IsNaN(_heights[i] + _heights[i + 1] + _heights[i + Width] + _heights[i + Width + 1])
               || !source.IsValidCell(x, z) || source.IsCellHole(x, z);
    }

    /// <summary>
    /// Whether two heights are the same up to the rounding of adding and removing a terrain's altitude.
    /// </summary>
    private bool AreSame(float stored, float current)
    {
        if (stored == current) return true;
        if (float.IsNaN(stored) || float.IsNaN(current)) return float.IsNaN(stored) && float.IsNaN(current);
        return MathF.Abs(stored - current) <= 5e-7f * (MathF.Abs(stored) + 2f * MathF.Abs(_originY));
    }

    /// <summary>
    /// Whether the data still fits after the terrain moved or was scaled. Looks at a few points only, the search for
    /// edits finds the rest.
    /// </summary>
    public bool TryMoveTo(ITerrainHeightProvider source, float originY)
    {
        if (source.Width != Width || source.Height != Depth) return false;
        const int Samples = 8;
        float previous = _originY;
        _originY = originY;
        for (int i = 0; i < Samples * Samples; i++)
        {
            int x = (int)((long)(Width - 1) * (i % Samples) / (Samples - 1));
            int z = (int)((long)(Depth - 1) * (i / Samples) / (Samples - 1));
            if (AreSame(_heights[z * Width + x], Read(source, x, z))) continue;
            _originY = previous;
            return false;
        }
        return true;
    }

    /// <summary>
    /// Reads grid points again and brings everything that depends on them up to date. The simulation must not run.
    /// </summary>
    public void Update(ITerrainHeightProvider source, int minX, int minZ, int maxX, int maxZ, ref HeightfieldEdit edit)
    {
        minX = Math.Max(minX, 0);
        minZ = Math.Max(minZ, 0);
        maxX = Math.Min(maxX, Width - 1);
        maxZ = Math.Min(maxZ, Depth - 1);
        HeightfieldEdit found = HeightfieldEdit.None;

        for (int z = minZ; z <= maxZ; z++)
            for (int x = minX; x <= maxX; x++)
            {
                ref float stored = ref _heights[z * Width + x];
                float current = Read(source, x, z);
                if (AreSame(stored, current)) continue;
                found.Include(x, z);
                found.Heights.Include(stored);
                found.Heights.Include(current);
                stored = current;
            }

        for (int z = Math.Max(minZ - 1, 0); z <= Math.Min(maxZ, _cellsZ - 1); z++)
            for (int x = Math.Max(minX - 1, 0); x <= Math.Min(maxX, _cellsX - 1); x++)
            {
                ref uint word = ref _holes[z * _holeStride + (x >> 5)];
                uint bit = 1u << x;
                bool missing = IsMissing(source, x, z);
                if (missing == ((word & bit) != 0)) continue;
                word ^= bit;
                for (int corner = 0; corner < 4; corner++)
                {
                    found.Include(x + (corner & 1), z + (corner >> 1));
                    found.Heights.Include(_heights[(z + (corner >> 1)) * Width + x + (corner & 1)]);
                }
            }

        if (found.IsEmpty) return;
        UpdateTiles(Math.Max(found.MinX - 1, 0) >> TileShift, Math.Max(found.MinZ - 1, 0) >> TileShift,
            Math.Min(found.MaxX, _cellsX - 1) >> TileShift, Math.Min(found.MaxZ, _cellsZ - 1) >> TileShift);

        // The triangles at the changed points moved up to their other corners.
        for (int z = Math.Max(found.MinZ - 1, 0); z <= Math.Min(found.MaxZ + 1, Depth - 1); z++)
            for (int x = Math.Max(found.MinX - 1, 0); x <= Math.Min(found.MaxX + 1, Width - 1); x++)
                found.Heights.Include(_heights[z * Width + x]);
        edit.Include(found);
    }

    /// <summary>
    /// Looks at the next few tiles for differences to the source, in each only at every fourth point along X and Z, and
    /// at other ones in the next round. Where it finds one it compares everything around it, so an edit is taken over as
    /// a whole and not tile by tile over many frames.
    /// </summary>
    public void SearchEdits(ITerrainHeightProvider source, int tileCount, ref HeightfieldEdit edit)
    {
        for (int i = 0; i < tileCount; i++)
        {
            int tile = _nextTile;
            if (++_nextTile == _tilesX * _tilesZ)
            {
                _nextTile = 0;
                _round++;
            }
            if (!LooksEdited(source, tile) || !UpdateTile(source, tile, ref edit)) continue;

            _visits ??= new int[_tilesX * _tilesZ];
            _visit++;
            _visits[tile] = _visit;
            s_edited.Push(tile);
            while (s_edited.TryPop(out tile))
            {
                int tileX = tile % _tilesX, tileZ = tile / _tilesX;
                for (int z = Math.Max(tileZ - 1, 0); z <= Math.Min(tileZ + 1, _tilesZ - 1); z++)
                    for (int x = Math.Max(tileX - 1, 0); x <= Math.Min(tileX + 1, _tilesX - 1); x++)
                    {
                        int neighbour = z * _tilesX + x;
                        if (_visits[neighbour] == _visit) continue;
                        _visits[neighbour] = _visit;
                        if (UpdateTile(source, neighbour, ref edit)) s_edited.Push(neighbour);
                    }
            }
        }
    }

    private bool LooksEdited(ITerrainHeightProvider source, int tile)
    {
        const int Step = 4;
        // Sixteen rounds see all points. The factor keeps the points of one round away from those of the last.
        int offset = (int)(_round * 5 % (Step * Step));
        int tileX = tile % _tilesX, tileZ = tile / _tilesX;
        int firstX = (tileX << TileShift) + offset % Step, firstZ = (tileZ << TileShift) + offset / Step;
        // The last tile has the points on the far edge as well, see UpdateTile.
        int lastX = tileX == _tilesX - 1 ? Width - 1 : firstX | (TileSize - 1);
        int lastZ = tileZ == _tilesZ - 1 ? Depth - 1 : firstZ | (TileSize - 1);
        for (int z = firstZ; z <= lastZ; z += Step)
            for (int x = firstX; x <= lastX; x += Step)
            {
                if (!AreSame(_heights[z * Width + x], Read(source, x, z))) return true;
                if (x < _cellsX && z < _cellsZ && IsMissing(source, x, z) != ((_holes[z * _holeStride + (x >> 5)] & (1u << x)) != 0)) return true;
            }
        return false;
    }

    private bool UpdateTile(ITerrainHeightProvider source, int tile, ref HeightfieldEdit edit)
    {
        int tileX = tile % _tilesX, tileZ = tile / _tilesX;
        HeightfieldEdit found = HeightfieldEdit.None;
        // Points between two tiles belong to the later one, those on the far edges to the last.
        Update(source, tileX << TileShift, tileZ << TileShift,
            tileX == _tilesX - 1 ? Width - 1 : (tileX << TileShift) + TileSize - 1,
            tileZ == _tilesZ - 1 ? Depth - 1 : (tileZ << TileShift) + TileSize - 1, ref found);
        edit.Include(found);
        return !found.IsEmpty;
    }

    private void UpdateTiles(int minTileX, int minTileZ, int maxTileX, int maxTileZ)
    {
        for (int tileZ = minTileZ; tileZ <= maxTileZ; tileZ++)
            for (int tileX = minTileX; tileX <= maxTileX; tileX++)
            {
                HeightRange range = HeightRange.Empty;
                int lastX = Math.Min((tileX + 1) << TileShift, _cellsX), lastZ = Math.Min((tileZ + 1) << TileShift, _cellsZ);
                for (int z = tileZ << TileShift; z <= lastZ; z++)
                    foreach (float height in _heights.AsSpan(z * Width + (tileX << TileShift), lastX - (tileX << TileShift) + 1))
                        range.Include(height);
                _tiles[tileZ * _tilesX + tileX] = range;
            }

        HeightRange all = HeightRange.Empty;
        foreach (ref readonly HeightRange tile in _tiles.AsSpan(0, _tilesX * _tilesZ))
            all.Include(tile);
        // Nothing but missing heights: an empty box somewhere instead of an inverted one.
        _tiles[^1] = all.Min <= all.Max ? all : default;
    }
}
