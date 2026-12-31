// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using BepuPhysics.Trees;

using BepuUtilities.Memory;

using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

using KernelMesh = BepuPhysics.Collidables.Mesh;
using KernelTriangle = BepuPhysics.Collidables.Triangle;
using NVector3 = System.Numerics.Vector3;

namespace XEngine.Bepu2;

/// <summary>
/// The collision data of a <see cref="Mesh"/>: its triangles, and on first use the search tree of the concave shape
/// and the convex hull. Built once per mesh through <see cref="PhysicsWorld.BakeMesh"/> and shared by every collider,
/// body and scene that uses the mesh.
/// </summary>
public sealed class BakedPhysicsMesh
{
    private readonly NVector3[] _corners; // three per triangle, counter-clockwise seen from the front
    private readonly NVector3[]? _hullPoints;

    private MeshVariant? _mesh, _mirroredMesh;
    private HullBake? _hull;
    private bool _hullBuilt;

    private BakedPhysicsMesh(NVector3[] corners, NVector3[]? hullPoints, uint version, bool preBaked)
    {
        _corners = corners;
        _hullPoints = hullPoints;
        Version = version;
        UsesPreBakedTriangleMesh = preBaked;

        if (corners.Length == 0) return;
        Min = Max = corners[0];
        foreach (NVector3 corner in corners)
        {
            Min = NVector3.Min(Min, corner);
            Max = NVector3.Max(Max, corner);
        }
    }

    /// <summary>The <see cref="Mesh.Version"/> this was baked from, used to detect staleness.</summary>
    public uint Version { get; }

    /// <summary>True when the triangles came from the collision data the model importer stored.</summary>
    public bool UsesPreBakedTriangleMesh { get; }

    /// <summary>Number of triangles, without degenerate ones.</summary>
    public int TriangleCount => _corners.Length / 3;

    internal NVector3 Min { get; }
    internal NVector3 Max { get; }

    /// <summary>Gets the corners of a triangle in mesh space, counter-clockwise seen from its front.</summary>
    /// <exception cref="ArgumentOutOfRangeException">If the index is outside <see cref="TriangleCount"/>.</exception>
    public void GetTriangle(int index, out Float3 a, out Float3 b, out Float3 c)
    {
        if ((uint)index >= (uint)TriangleCount)
            throw new ArgumentOutOfRangeException(nameof(index));
        a = _corners[index * 3].ToEngine();
        b = _corners[index * 3 + 1].ToEngine();
        c = _corners[index * 3 + 2].ToEngine();
    }

    internal ReadOnlySpan<NVector3> Corners => _corners;

    /// <summary>
    /// Bakes a mesh. This is pure CPU work, so it is safe to call from any thread. Prefer
    /// <see cref="PhysicsWorld.BakeMesh"/>, which caches and shares the result per mesh.
    /// </summary>
    public static BakedPhysicsMesh Build(Mesh mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);

        uint version = mesh.Version;
        NVector3[]? hullPoints = null;
        if (mesh.PreBakeConvexCollisionMesh && mesh.PreBakedCollisionConvexVertices is { Length: > 0 } convex)
        {
            hullPoints = new NVector3[convex.Length];
            for (int i = 0; i < convex.Length; i++)
                hullPoints[i] = convex[i].ToNumerics();
        }

        if (mesh.PreBakeTriangleCollisionMesh && mesh.PreBakedCollisionTriangleVertices is { } vertices
            && mesh.PreBakedCollisionTriangles is { } triangles)
        {
            var cooked = new List<NVector3>(triangles.Length * 3);
            for (int i = 0; i < triangles.Length; i++)
                AddTriangle(cooked, vertices, (uint)triangles[i].IndexA, (uint)triangles[i].IndexB, (uint)triangles[i].IndexC);
            return new BakedPhysicsMesh(cooked.ToArray(), hullPoints, version, preBaked: true);
        }

        return new BakedPhysicsMesh(ExtractTriangles(mesh), hullPoints, version, preBaked: false);
    }

    /// <summary>The convex hull of the mesh, or null when it has no usable vertices.</summary>
    internal HullBake? Hull
    {
        get
        {
            lock (_corners)
            {
                if (!_hullBuilt)
                {
                    _hull = HullBake.Create(_hullPoints ?? _corners);
                    _hullBuilt = true;
                }
                return _hull;
            }
        }
    }

    /// <summary>
    /// The concave shape at scale 1. <paramref name="mirrored"/> is the mesh with X negated: a negative scale turns the
    /// triangles inside out, so it has to start from triangles that are inside out already.
    /// </summary>
    internal MeshVariant GetMesh(bool mirrored)
    {
        lock (_corners)
        {
            if (mirrored) return _mirroredMesh ??= new MeshVariant(_corners, mirrored: true);
            return _mesh ??= new MeshVariant(_corners, mirrored: false);
        }
    }

    private static NVector3[] ExtractTriangles(Mesh mesh)
    {
        Float3[] vertices = mesh.VerticesForEngine;
        uint[] indices = mesh.IndicesForEngine;
        var corners = new List<NVector3>(indices.Length);

        int subMeshCount = mesh.SubMeshCount;
        for (int subMeshIndex = 0; subMeshIndex < subMeshCount; subMeshIndex++)
        {
            SubMeshDescriptor subMesh = mesh.GetSubMesh(subMeshIndex);
            if (subMesh.IndexStart < 0 || subMesh.IndexCount <= 0 || subMesh.IndexStart >= indices.Length)
                continue;

            int start = subMesh.IndexStart;
            int end = (int)Math.Min(indices.Length, (long)start + subMesh.IndexCount);

            switch (subMesh.Topology)
            {
                case Topology.Triangles:
                    for (int i = start; i + 2 < end; i += 3)
                        AddTriangle(corners, vertices, indices[i], indices[i + 1], indices[i + 2]);
                    break;

                case Topology.TriangleStrip:
                    for (int i = start; i + 2 < end; i++)
                    {
                        // Alternate winding so adjacent strip triangles keep the same front face.
                        if (((i - start) & 1) == 0)
                            AddTriangle(corners, vertices, indices[i], indices[i + 1], indices[i + 2]);
                        else
                            AddTriangle(corners, vertices, indices[i + 1], indices[i], indices[i + 2]);
                    }
                    break;

                case Topology.TriangleFan:
                    for (int i = start + 1; i + 1 < end; i++)
                        AddTriangle(corners, vertices, indices[start], indices[i], indices[i + 1]);
                    break;

                case Topology.Quads:
                    for (int i = start; i + 3 < end; i += 4)
                    {
                        AddTriangle(corners, vertices, indices[i], indices[i + 1], indices[i + 2]);
                        AddTriangle(corners, vertices, indices[i], indices[i + 2], indices[i + 3]);
                    }
                    break;

                // Lines, line strips, loops, and points have no collision surface.
                default:
                    break;
            }
        }

        return corners.ToArray();
    }

    private static void AddTriangle(List<NVector3> corners, Float3[] vertices, uint i0, uint i1, uint i2)
    {
        if (i0 >= vertices.Length || i1 >= vertices.Length || i2 >= vertices.Length)
            return;

        NVector3 a = vertices[i0].ToNumerics(), b = vertices[i1].ToNumerics(), c = vertices[i2].ToNumerics();

        // Degenerate and non-finite triangles have no normal to collide with. Written so that NaN is dropped too.
        if (!(NVector3.Cross(b - a, c - a).LengthSquared() > 1e-24f) || !BepuMath.IsFinite(a + b + c))
            return;

        corners.Add(a);
        corners.Add(b);
        corners.Add(c);
    }
}

/// <summary>The triangles and search tree of a baked mesh in the simulation's layout.</summary>
internal sealed class MeshVariant
{
    private readonly PinnedMemory _memory;
    private readonly KernelMesh _mesh;

    public MeshVariant(NVector3[] corners, bool mirrored)
    {
        int count = corners.Length / 3;
        var pool = new BufferPool();
        try
        {
            KernelMesh source = Create(corners, mirrored, pool);
            _memory = new PinnedMemory(
                PinnedMemory.SizeOf<KernelTriangle>(count)
                + PinnedMemory.SizeOf<Node>(source.Tree.NodeCount)
                + PinnedMemory.SizeOf<Metanode>(source.Tree.NodeCount)
                + PinnedMemory.SizeOf<Leaf>(source.Tree.LeafCount));
            _mesh.Triangles = _memory.Copy(source.Triangles, count);
            _mesh.Tree.Nodes = _memory.Copy(source.Tree.Nodes, source.Tree.NodeCount);
            _mesh.Tree.Metanodes = _memory.Copy(source.Tree.Metanodes, source.Tree.NodeCount);
            _mesh.Tree.Leaves = _memory.Copy(source.Tree.Leaves, source.Tree.LeafCount);
            _mesh.Tree.NodeCount = source.Tree.NodeCount;
            _mesh.Tree.LeafCount = source.Tree.LeafCount;
        }
        finally
        {
            pool.Clear();
        }
    }

    /// <summary>A shape that shares this object's memory, so it must be removed but never disposed.</summary>
    public KernelMesh WithScale(NVector3 scale, bool doubleSided)
    {
        KernelMesh mesh = _mesh;
        mesh.Scale = scale;
        mesh.DoubleSided = doubleSided;
        return mesh;
    }

    /// <summary>
    /// Builds a mesh whose memory belongs to <paramref name="pool"/>. The simulation's triangles are clockwise seen
    /// from the front and the engine's counter-clockwise, hence the swapped corners.
    /// </summary>
    public static KernelMesh Create(ReadOnlySpan<NVector3> corners, bool mirrored, BufferPool pool)
    {
        pool.Take(corners.Length / 3, out Buffer<KernelTriangle> triangles);
        for (int i = 0; i < triangles.Length; i++)
        {
            NVector3 a = corners[i * 3], b = corners[i * 3 + 1], c = corners[i * 3 + 2];
            if (mirrored)
            {
                a.X = -a.X;
                b.X = -b.X;
                c.X = -c.X;
                triangles[i] = new KernelTriangle(a, b, c);
            }
            else
            {
                triangles[i] = new KernelTriangle(a, c, b);
            }
        }
        return new KernelMesh(triangles, NVector3.One, pool);
    }
}
