// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuPhysics.Trees;

using BepuUtilities;
using BepuUtilities.Memory;

using NQuaternion = System.Numerics.Quaternion;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// A regular grid of heights as a shape of the simulation: two triangles per cell, split from the corner with the
/// lowest X and Z to the one opposite, solid below. The triangles are never stored, and where to look for them follows
/// from the position, so nothing has to be built and a query costs as much as the cells it passes.
/// </summary>
/// <remarks>
/// Only for statics, which must not be rotated. Grid point (0, 0) is the origin of the shape. The child index of a
/// triangle is <c>2 * (z * cells along X + x)</c>, plus 1 for the half on the side of larger Z.
/// <para>
/// One sided: a ray only hits a triangle from above. What happens to bodies that got below the surface is decided in
/// <see cref="HeightfieldContacts"/>.
/// </para>
/// </remarks>
internal unsafe struct Heightfield : IHomogeneousCompoundShape<Triangle, TriangleWide>
{
    /// <summary>First type id the simulation does not use itself.</summary>
    public const int Id = 9;

    public static int TypeId => Id;

    private readonly float* _heights;
    private readonly uint* _holes;
    private readonly HeightRange* _tiles;
    private readonly int _width, _cellsX, _cellsZ, _tilesX, _holeStride;
    private readonly float _cellSize, _inverseCellSize;
    private readonly HeightRange* _range;

    public Heightfield(float* heights, uint* holes, HeightRange* tiles, int width, int depth, float cellSize)
    {
        _heights = heights;
        _holes = holes;
        _tiles = tiles;
        _width = width;
        _cellsX = width - 1;
        _cellsZ = depth - 1;
        _tilesX = (_cellsX + HeightfieldData.TileSize - 1) >> HeightfieldData.TileShift;
        _holeStride = (_cellsX + 31) >> 5;
        _range = tiles + _tilesX * ((_cellsZ + HeightfieldData.TileSize - 1) >> HeightfieldData.TileShift);
        _cellSize = cellSize;
        _inverseCellSize = 1f / cellSize;
    }

    public readonly float CellSize => _cellSize;

    /// <summary>Cells along X and Z.</summary>
    public readonly int CellsX => _cellsX;
    public readonly int CellsZ => _cellsZ;

    public readonly int ChildCount => _cellsX * _cellsZ * 2;

    /// <summary>The heights are memory of <see cref="HeightfieldData"/>.</summary>
    public readonly void Dispose(BufferPool pool) { }

    public static ShapeBatch CreateShapeBatch(BufferPool pool, int initialCapacity, Shapes shapeBatches)
        => new HomogeneousCompoundShapeBatch<Heightfield, Triangle, TriangleWide>(pool, initialCapacity);

    // ---- Triangles -------------------------------------------------------------------------------

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly bool IsHole(int x, int z) => (_holes[z * _holeStride + (x >> 5)] & (1u << x)) != 0;

    /// <summary>
    /// Finds a triangle relative to a grid point near it. Far from the terrain's corner that is more precise than
    /// taking the difference of two large coordinates.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void GetTriangle(int index, int originX, int originZ, float originY, out Triangle triangle)
    {
        int cell = index >> 1;
        int z = Math.DivRem(cell, _cellsX, out int x);
        float* corner = _heights + z * _width + x;
        float x0 = (x - originX) * _cellSize, x1 = (x + 1 - originX) * _cellSize;
        float z0 = (z - originZ) * _cellSize, z1 = (z + 1 - originZ) * _cellSize;

        // The front of a triangle is clockwise for the simulation.
        triangle.A = new NVector3(x0, corner[0] - originY, z0);
        var opposite = new NVector3(x1, corner[_width + 1] - originY, z1);
        if ((index & 1) == 0)
        {
            triangle.B = new NVector3(x1, corner[1] - originY, z0);
            triangle.C = opposite;
        }
        else
        {
            triangle.B = opposite;
            triangle.C = new NVector3(x0, corner[_width] - originY, z1);
        }
    }

    public readonly void GetLocalChild(int childIndex, out Triangle childData) => GetTriangle(childIndex, 0, 0, 0f, out childData);

    public readonly void GetPosedLocalChild(int childIndex, out Triangle childData, out RigidPose childPose)
    {
        int cell = childIndex >> 1;
        int z = Math.DivRem(cell, _cellsX, out int x);
        float y = _heights[z * _width + x];
        GetTriangle(childIndex, x, z, y, out childData);
        NVector3 center = (childData.A + childData.B + childData.C) * (1f / 3f);
        childData.A -= center;
        childData.B -= center;
        childData.C -= center;
        childPose = new RigidPose(center + new NVector3(x * _cellSize, y, z * _cellSize));
    }

    public readonly void GetLocalChild(int childIndex, ref TriangleWide childData)
    {
        GetLocalChild(childIndex, out Triangle triangle);
        childData.WriteFirst(triangle);
    }

    /// <summary>The grid point nearest to a position, and its height.</summary>
    public readonly void GetNearestPoint(NVector3 position, out int x, out int z, out float height)
    {
        x = (int)Math.Clamp(position.X * _inverseCellSize + 0.5f, 0f, _cellsX);
        z = (int)Math.Clamp(position.Z * _inverseCellSize + 0.5f, 0f, _cellsZ);
        height = _heights[z * _width + x];
        if (float.IsNaN(height)) height = position.Y;
    }

    /// <summary>
    /// The surface above or below a position. False next to the terrain. In a hole the surface that is missing there is
    /// returned, with <paramref name="solid"/> false.
    /// </summary>
    public readonly bool TryGetSurface(float x, float z, out float height, out NVector3 normal, out bool solid)
    {
        x *= _inverseCellSize;
        z *= _inverseCellSize;
        if (!(x >= 0f && z >= 0f && x <= _cellsX && z <= _cellsZ))
        {
            height = 0f;
            normal = default;
            solid = false;
            return false;
        }

        int cellX = Math.Min((int)x, _cellsX - 1), cellZ = Math.Min((int)z, _cellsZ - 1);
        x -= cellX;
        z -= cellZ;
        ReadSlopes(cellX, cellZ, x < z, out float corner, out float slopeX, out float slopeZ);
        height = corner + x * slopeX + z * slopeZ;
        normal = NVector3.Normalize(new NVector3(-slopeX, _cellSize, -slopeZ));
        solid = !IsHole(cellX, cellZ);
        return true;
    }

    /// <summary>Rise per cell along X and Z of one half of a cell, starting from its first corner.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly void ReadSlopes(int cellX, int cellZ, bool second, out float corner, out float slopeX, out float slopeZ)
    {
        float* heights = _heights + cellZ * _width + cellX;
        corner = heights[0];
        float opposite = heights[_width + 1];
        if (second)
        {
            slopeZ = heights[_width] - corner;
            slopeX = opposite - heights[_width];
        }
        else
        {
            slopeX = heights[1] - corner;
            slopeZ = opposite - heights[1];
        }
    }

    // ---- Bounds ----------------------------------------------------------------------------------

    public readonly void ComputeBounds(NQuaternion orientation, out NVector3 min, out NVector3 max)
    {
        // Reaches into the ground, so that a thin body that just went through a flat terrain is still tested with it.
        min = new NVector3(0f, _range->Min - 0.25f * _cellSize, 0f);
        max = new NVector3(_cellsX * _cellSize, _range->Max, _cellsZ * _cellSize);
    }

    // ---- Overlaps --------------------------------------------------------------------------------

    /// <summary>
    /// The triangles a shape may touch during a step. Triangles above the shape count as well: the terrain is solid
    /// down to there.
    /// </summary>
    public readonly void FindLocalOverlaps<TOverlaps, TSubpairOverlaps>(ref Buffer<OverlapQueryForPair> pairs, BufferPool pool, Shapes shapes, ref TOverlaps overlaps)
        where TOverlaps : struct, ICollisionTaskOverlaps<TSubpairOverlaps>
        where TSubpairOverlaps : struct, ICollisionTaskSubpairOverlaps
    {
        for (int i = 0; i < pairs.Length; i++)
        {
            ref OverlapQueryForPair pair = ref pairs[i];
            var collector = new Collector<TSubpairOverlaps> { Pool = pool, Overlaps = Unsafe.AsPointer(ref overlaps.GetOverlapsForPair(i)) };
            ref Heightfield terrain = ref Unsafe.AsRef<Heightfield>(pair.Container);
            // The box only grows with the speed of the shape. One that hovers a hair above the ground, on its way up
            // from a bump, would have no contact at all and drop before the next one.
            NVector3 size = pair.Max - pair.Min;
            var margin = new NVector3(0.05f * BepuMath.MinComponent(size) + 0.01f * terrain._cellSize);
            NVector3 max = pair.Max + margin;
            max.Y = float.MaxValue;
            terrain.VisitBox(pair.Min - margin, max, ref collector);
        }
    }

    public readonly void FindLocalOverlaps<TEnumerator>(NVector3 min, NVector3 max, BufferPool pool, Shapes shapes, ref TEnumerator enumerator)
        where TEnumerator : IBreakableForEach<int>
        => VisitBox(min, max, ref enumerator);

    private struct Collector<TOverlaps> : IBreakableForEach<int> where TOverlaps : ICollisionTaskSubpairOverlaps
    {
        public BufferPool Pool;
        public void* Overlaps;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool LoopBody(int index)
        {
            Unsafe.AsRef<TOverlaps>(Overlaps).Allocate(Pool) = index;
            return true;
        }
    }

    /// <summary>Cells between two local coordinates, or an empty range next to the terrain.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly void GetCells(float min, float max, int count, out int first, out int last)
    {
        // A little more than asked for: a contact on the line between two cells needs the triangles of both, or it is
        // not recognized as one on an inner edge.
        const float Margin = 1e-3f;
        first = (int)Math.Clamp(min * _inverseCellSize - Margin, 0f, count);
        last = (int)Math.Clamp(max * _inverseCellSize + Margin, -1f, count - 1);
        if (max * _inverseCellSize + Margin < 0f) last = -1;
    }

    private readonly void VisitBox<TVisitor>(NVector3 min, NVector3 max, ref TVisitor visitor) where TVisitor : IBreakableForEach<int>
    {
        GetCells(min.X, max.X, _cellsX, out int firstX, out int lastX);
        GetCells(min.Z, max.Z, _cellsZ, out int firstZ, out int lastZ);
        if (firstX > lastX || firstZ > lastZ) return;

        for (int tileZ = firstZ >> HeightfieldData.TileShift; tileZ <= lastZ >> HeightfieldData.TileShift; tileZ++)
            for (int tileX = firstX >> HeightfieldData.TileShift; tileX <= lastX >> HeightfieldData.TileShift; tileX++)
            {
                ref HeightRange tile = ref _tiles[tileZ * _tilesX + tileX];
                if (tile.Max < min.Y || tile.Min > max.Y) continue;

                int startX = tileX << HeightfieldData.TileShift, startZ = tileZ << HeightfieldData.TileShift;
                int endX = Math.Min(startX + HeightfieldData.TileSize - 1, lastX), endZ = Math.Min(startZ + HeightfieldData.TileSize - 1, lastZ);
                for (int z = Math.Max(startZ, firstZ); z <= endZ; z++)
                    for (int x = Math.Max(startX, firstX); x <= endX; x++)
                        if (!VisitCell(x, z, min.Y, max.Y, ref visitor))
                            return;
            }
    }

    /// <summary>Visits the triangles of a cell that reach into a range of heights. False when the visitor had enough.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly bool VisitCell<TVisitor>(int x, int z, float minY, float maxY, ref TVisitor visitor) where TVisitor : IBreakableForEach<int>
    {
        if (IsHole(x, z)) return true;
        float* corner = _heights + z * _width + x;
        float near = corner[0], right = corner[1], left = corner[_width], far = corner[_width + 1];
        float low = MathF.Min(near, far), high = MathF.Max(near, far);
        int index = (z * _cellsX + x) * 2;
        if (MathF.Min(low, right) <= maxY && MathF.Max(high, right) >= minY && !visitor.LoopBody(index)) return false;
        if (MathF.Min(low, left) <= maxY && MathF.Max(high, left) >= minY && !visitor.LoopBody(index + 1)) return false;
        return true;
    }

    /// <summary>The triangles whose boxes a moving box meets on its way.</summary>
    public readonly void FindLocalOverlaps<TOverlaps>(NVector3 min, NVector3 max, NVector3 sweep, float maximumT, BufferPool pool, Shapes shapes, void* overlaps)
        where TOverlaps : ICollisionTaskSubpairOverlaps
    {
        var visitor = new Collector<TOverlaps> { Pool = pool, Overlaps = overlaps };
        NVector3 end = sweep * maximumT;
        GetCells(min.Z + MathF.Min(end.Z, 0f), max.Z + MathF.Max(end.Z, 0f), _cellsZ, out int firstZ, out int lastZ);
        float tileLength = HeightfieldData.TileSize * _cellSize;

        for (int tileZ = firstZ >> HeightfieldData.TileShift; tileZ <= lastZ >> HeightfieldData.TileShift && firstZ <= lastZ; tileZ++)
        {
            // First the time in which the box is above this row of tiles, then the tiles it is above during that time.
            float start = 0f, stop = maximumT;
            if (!ClipToSlab(min.Z, max.Z, sweep.Z, tileZ * tileLength, (tileZ + 1) * tileLength, ref start, ref stop)) continue;
            GetCells(min.X + MathF.Min(sweep.X * start, sweep.X * stop), max.X + MathF.Max(sweep.X * start, sweep.X * stop), _cellsX, out int firstX, out int lastX);

            for (int tileX = firstX >> HeightfieldData.TileShift; tileX <= lastX >> HeightfieldData.TileShift && firstX <= lastX; tileX++)
            {
                float tileStart = start, tileStop = stop;
                ref HeightRange tile = ref _tiles[tileZ * _tilesX + tileX];
                if (ClipToSlab(min.X, max.X, sweep.X, tileX * tileLength, (tileX + 1) * tileLength, ref tileStart, ref tileStop)
                    && ClipToSlab(min.Y, max.Y, sweep.Y, tile.Min, tile.Max, ref tileStart, ref tileStop))
                    SweepTile(tileX, tileZ, min, max, sweep, tileStart, tileStop, ref visitor);
            }
        }
    }

    private readonly void SweepTile<TVisitor>(int tileX, int tileZ, NVector3 min, NVector3 max, NVector3 sweep, float start, float stop, ref TVisitor visitor)
        where TVisitor : IBreakableForEach<int>
    {
        int tileFirstX = tileX << HeightfieldData.TileShift, tileFirstZ = tileZ << HeightfieldData.TileShift;
        GetCells(min.Z + MathF.Min(sweep.Z * start, sweep.Z * stop), max.Z + MathF.Max(sweep.Z * start, sweep.Z * stop), _cellsZ, out int firstZ, out int lastZ);
        lastZ = Math.Min(lastZ, tileFirstZ + HeightfieldData.TileSize - 1);
        for (int z = Math.Max(firstZ, tileFirstZ); z <= lastZ; z++)
        {
            float rowStart = start, rowStop = stop;
            if (!ClipToSlab(min.Z, max.Z, sweep.Z, z * _cellSize, (z + 1) * _cellSize, ref rowStart, ref rowStop)) continue;
            GetCells(min.X + MathF.Min(sweep.X * rowStart, sweep.X * rowStop), max.X + MathF.Max(sweep.X * rowStart, sweep.X * rowStop), _cellsX, out int firstX, out int lastX);
            lastX = Math.Min(lastX, tileFirstX + HeightfieldData.TileSize - 1);
            for (int x = Math.Max(firstX, tileFirstX); x <= lastX; x++)
            {
                float cellStart = rowStart, cellStop = rowStop;
                if (!ClipToSlab(min.X, max.X, sweep.X, x * _cellSize, (x + 1) * _cellSize, ref cellStart, ref cellStop)) continue;
                VisitCell(x, z, min.Y + MathF.Min(sweep.Y * cellStart, sweep.Y * cellStop), max.Y + MathF.Max(sweep.Y * cellStart, sweep.Y * cellStop), ref visitor);
            }
        }
    }

    /// <summary>Shortens a time span to the part in which a moving interval overlaps a fixed one. False when it never does.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly bool ClipToSlab(float min, float max, float speed, float low, float high, ref float start, ref float stop)
    {
        // The margin outweighs the rounding of the divisions below.
        float margin = 1e-3f * _cellSize;
        low -= margin;
        high += margin;
        if (speed == 0f) return max >= low && min <= high;
        float inverse = 1f / speed;
        float enter = (speed > 0f ? low - max : high - min) * inverse;
        float leave = (speed > 0f ? high - min : low - max) * inverse;
        start = MathF.Max(start, enter);
        stop = MathF.Min(stop, leave);
        return start <= stop;
    }

    // ---- Rays ------------------------------------------------------------------------------------

    public readonly void RayTest<TRayHitHandler>(in RigidPose pose, in RayData ray, ref float maximumT, BufferPool pool, ref TRayHitHandler hitHandler)
        where TRayHitHandler : struct, IShapeRayHitHandler
    {
        if (TryHit(ray.Origin - pose.Position, ray.Direction, maximumT, out float t, out NVector3 normal, out int index))
            hitHandler.OnRayHit(ray, ref maximumT, t, normal, index);
    }

    public readonly void RayTest<TRayHitHandler>(in RigidPose pose, ref RaySource rays, BufferPool pool, ref TRayHitHandler hitHandler)
        where TRayHitHandler : struct, IShapeRayHitHandler
    {
        for (int i = 0; i < rays.RayCount; i++)
        {
            rays.GetRay(i, out RayData* ray, out float* maximumT);
            RayTest(pose, *ray, ref *maximumT, pool, ref hitHandler);
        }
    }

    /// <summary>
    /// Follows a ray from cell to cell to the first place where it goes from above the surface to below it.
    /// </summary>
    /// <remarks>
    /// Looking for the change of sides instead of testing triangles leaves no cracks: a ray that is above the surface
    /// at the end of one cell and, by a rounding error, below it at the start of the next has hit the edge between them.
    /// </remarks>
    private readonly bool TryHit(NVector3 origin, NVector3 direction, float maximumT, out float t, out NVector3 normal, out int index)
    {
        t = 0f;
        normal = default;
        index = -1;

        // Only the part inside the terrain's box can hit. Its bottom and top are moved out a little, so that a flat
        // terrain is a box as well.
        float heightMargin = 1e-3f * _cellSize + 1e-5f * (MathF.Abs(_range->Min) + MathF.Abs(_range->Max));
        float start = 0f, end = maximumT;
        if (!ClipRay(origin.X, direction.X, 0f, _cellsX * _cellSize, ref start, ref end)
            || !ClipRay(origin.Z, direction.Z, 0f, _cellsZ * _cellSize, ref start, ref end)
            || !ClipRay(origin.Y, direction.Y, _range->Min - heightMargin, _range->Max + heightMargin, ref start, ref end)) return false;

        // From here on t counts from where the ray enters the box, which keeps it precise for rays from far away.
        end -= start;
        float originX = (origin.X + direction.X * start) * _inverseCellSize, stepX = direction.X * _inverseCellSize;
        float originZ = (origin.Z + direction.Z * start) * _inverseCellSize, stepZ = direction.Z * _inverseCellSize;
        float originY = origin.Y + direction.Y * start;
        int x = (int)Math.Clamp(originX, 0f, _cellsX - 1), z = (int)Math.Clamp(originZ, 0f, _cellsZ - 1);
        // A ray that starts on a line and goes back belongs to the cell before it.
        if (stepX < 0f && x > 0 && originX == x) x--;
        if (stepZ < 0f && z > 0 && originZ == z) z--;

        Side side = Side.Unknown;
        float now = 0f;
        bool newTile = true;
        while (true)
        {
            if (newTile)
            {
                // Passing a tile above its highest or below its lowest point takes one step.
                int tileX = x >> HeightfieldData.TileShift, tileZ = z >> HeightfieldData.TileShift;
                int borderX = (stepX > 0f ? tileX + 1 : tileX) << HeightfieldData.TileShift, borderZ = (stepZ > 0f ? tileZ + 1 : tileZ) << HeightfieldData.TileShift;
                float leaveX = TimeAt(borderX, originX, stepX), leaveZ = TimeAt(borderZ, originZ, stepZ);
                float leave = MathF.Min(leaveX, leaveZ);
                float stop = MathF.Min(leave, end);
                float heightNow = originY + direction.Y * now, heightThen = originY + direction.Y * stop;
                ref HeightRange tile = ref _tiles[tileZ * _tilesX + tileX];
                bool above = MathF.Min(heightNow, heightThen) > tile.Max + heightMargin, below = MathF.Max(heightNow, heightThen) < tile.Min - heightMargin;
                if (above || below)
                {
                    if (leave >= end) return false;
                    side = above ? Side.Above : Side.Below;
                    now = MathF.Max(now, leave);
                    if (leaveX <= leaveZ)
                    {
                        x = stepX > 0f ? borderX : borderX - 1;
                        z = Math.Clamp((int)MathF.Floor(originZ + stepZ * now), tileZ << HeightfieldData.TileShift, (tileZ << HeightfieldData.TileShift) + HeightfieldData.TileSize - 1);
                        z = Math.Min(z, _cellsZ - 1);
                    }
                    else
                    {
                        z = stepZ > 0f ? borderZ : borderZ - 1;
                        x = Math.Clamp((int)MathF.Floor(originX + stepX * now), tileX << HeightfieldData.TileShift, (tileX << HeightfieldData.TileShift) + HeightfieldData.TileSize - 1);
                        x = Math.Min(x, _cellsX - 1);
                    }
                    if ((uint)x >= (uint)_cellsX || (uint)z >= (uint)_cellsZ) return false;
                    continue;
                }
                newTile = false;
            }

            float nextX = TimeAt(stepX > 0f ? x + 1 : x, originX, stepX), nextZ = TimeAt(stepZ > 0f ? z + 1 : z, originZ, stepZ);
            float next = MathF.Max(now, MathF.Min(nextX, nextZ));
            if (IsHole(x, z))
            {
                side = Side.Unknown;
            }
            else
            {
                // Where the ray crosses the line between the two triangles, if it does.
                float fromDiagonal = originX - x - (originZ - z), alongDiagonal = stepX - stepZ;
                float last = MathF.Min(next, end);
                float crossing = alongDiagonal != 0f ? -fromDiagonal / alongDiagonal : float.PositiveInfinity;
                bool crosses = crossing > now && crossing < last;
                if (!crosses) crossing = last;

                // The part before the crossing can be shorter than the rounding error, so its side follows from the direction.
                bool second = crosses ? alongDiagonal > 0f : fromDiagonal + alongDiagonal * (0.5f * (now + last)) < 0f;
                if (TryHitTriangle(x, z, second, now, crossing, originX - x, originY, originZ - z, stepX, direction.Y, stepZ, ref side, ref t, ref normal)
                    || (crosses && TryHitTriangle(x, z, second = !second, crossing, last, originX - x, originY, originZ - z, stepX, direction.Y, stepZ, ref side, ref t, ref normal)))
                {
                    t += start;
                    index = (z * _cellsX + x) * 2 + (second ? 1 : 0);
                    return t <= maximumT;
                }
            }

            if (next >= end) return false;
            now = next;
            if (nextX <= nextZ)
            {
                int previous = x;
                x += stepX > 0f ? 1 : -1;
                if ((uint)x >= (uint)_cellsX) return false;
                newTile = x >> HeightfieldData.TileShift != previous >> HeightfieldData.TileShift;
            }
            else
            {
                int previous = z;
                z += stepZ > 0f ? 1 : -1;
                if ((uint)z >= (uint)_cellsZ) return false;
                newTile = z >> HeightfieldData.TileShift != previous >> HeightfieldData.TileShift;
            }
        }
    }

    private enum Side { Unknown, Above, Below }

    /// <summary>Checks the part of a ray above or below one triangle. Coordinates are in cells, from the cell's corner.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly bool TryHitTriangle(int x, int z, bool second, float from, float to, float originX, float originY, float originZ,
        float stepX, float stepY, float stepZ, ref Side side, ref float t, ref NVector3 normal)
    {
        ReadSlopes(x, z, second, out float corner, out float slopeX, out float slopeZ);
        // Height above the triangle's plane as a function of time.
        float distance = originY - corner - originX * slopeX - originZ * slopeZ;
        float speed = stepY - stepX * slopeX - stepZ * slopeZ;
        float distanceAtEnd = distance + speed * to;
        if (side == Side.Unknown) side = distance + speed * from >= 0f ? Side.Above : Side.Below;

        if (side == Side.Above && distanceAtEnd <= 0f && speed < 0f)
        {
            t = Math.Clamp(-distance / speed, from, to);
            normal = NVector3.Normalize(new NVector3(-slopeX, _cellSize, -slopeZ));
            return true;
        }
        side = distanceAtEnd >= 0f ? Side.Above : Side.Below;
        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float TimeAt(int line, float origin, float step) => step != 0f ? (line - origin) / step : float.PositiveInfinity;

    private static bool ClipRay(float origin, float direction, float low, float high, ref float start, ref float end)
    {
        if (direction == 0f) return origin >= low && origin <= high;
        float inverse = 1f / direction;
        float enter = ((direction > 0f ? low : high) - origin) * inverse, leave = ((direction > 0f ? high : low) - origin) * inverse;
        start = MathF.Max(start, enter);
        end = MathF.Min(end, leave);
        return start <= end;
    }
}
