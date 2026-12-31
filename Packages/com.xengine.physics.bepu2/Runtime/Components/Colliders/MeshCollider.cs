// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Echo;
using XEngine.Runtime;
using XEngine.Vector;

using Mesh = XEngine.Runtime.Resources.Mesh;

namespace XEngine.Bepu2;

/// <summary>
/// Builds a physics collider from a Mesh asset: its triangles as they are, or its convex hull.
/// </summary>
/// <remarks>
/// Triangles are meant for level geometry. On a moving rigidbody prefer <see cref="Convex"/> or several simple
/// colliders: triangles have no inside, so whatever gets past the surface is not pushed out again, and two triangle
/// meshes do not collide with each other reliably.
/// </remarks>
[AddComponentMenu("Physics (Bepu2)/Colliders/Mesh Collider")]
[LabelText("Mesh Collider (Bepu2)")]
[ComponentIcon("\uf1b3")] // Cubes
public sealed class MeshCollider : Collider
{
    [SerializeField] private AssetRef<Mesh> mesh;
    [SerializeField] private bool convex = false;
    [SerializeField] private bool doubleSided = true;

    /// <summary>The mesh to collide with. Without one the mesh of a MeshRenderer on the same object is used.</summary>
    public AssetRef<Mesh> Mesh
    {
        get => mesh;
        set
        {
            mesh = value;
            OnValidate();
        }
    }

    /// <summary>
    /// Whether to use the convex hull of the mesh instead of its triangles.
    /// </summary>
    public bool Convex
    {
        get => convex;
        set
        {
            if (convex == value) return;
            convex = value;
            OnValidate();
        }
    }

    /// <summary>
    /// Whether the triangles also collide, and are hit by rays, from behind. True by default, which is what a placed
    /// mesh collider of the built-in physics does. Turn it off for closed meshes: a body that sank through the
    /// surface is then let out instead of being caught inside. No effect on a convex collider.
    /// </summary>
    public bool DoubleSided
    {
        get => doubleSided;
        set
        {
            if (doubleSided == value) return;
            doubleSided = value;
            OnValidate();
        }
    }

    public override RigidBodyShape[]? CreateShapes()
    {
        Mesh? source = FindMesh();
        if (source is null)
        {
            Debug.LogError("MeshCollider: no mesh assigned.");
            return null;
        }

        BakedPhysicsMesh baked = PhysicsWorld.BakeMesh(source);
        if (convex)
        {
            if (baked.Hull is { } hull) return [new ConvexHullShape(hull)];
        }
        else if (baked.TriangleCount > 0)
        {
            return [new TriangleMeshShape(baked, doubleSided)];
        }

        Debug.LogWarning("MeshCollider: mesh has no triangles.");
        return null;
    }

    /// <summary>
    /// The mesh to use. Waits for it when it is still streaming, because a collider is built once and would stay
    /// without a shape.
    /// </summary>
    private Mesh? FindMesh()
    {
        mesh.EnsureLoaded();
        if (mesh.Res is { } own) return own;

        MeshRenderer? renderer = GetComponent<MeshRenderer>();
        if (renderer is null) return null;
        AssetRef<Mesh> rendered = renderer.Mesh;
        rendered.EnsureLoaded();
        return rendered.Res;
    }

    public override void OnEnable()
    {
        if (mesh.IsExplicitNull)
        {
            MeshRenderer? renderer = GetComponent<MeshRenderer>();
            if (renderer is { IsDisposed: false }) mesh = renderer.Mesh;
        }
        base.OnEnable();
    }

    public override void DrawGizmosSelected()
    {
        Mesh? source = mesh.Res ?? GetComponent<MeshRenderer>()?.Mesh.Res;
        if (source is null) return;

        Float4x4 matrix = Float4x4.CreateTRS(Transform.Position, Transform.Rotation * Quaternion.FromEuler(Rotation), ClampScale(Transform.LossyScale));
        Debug.PushMatrix(matrix);

        Color color = GizmoColor;
        BakedPhysicsMesh baked = PhysicsWorld.BakeMesh(source);
        if (convex) DrawHull(baked, color);
        else DrawTriangles(baked, color);

        Debug.PopMatrix();
    }

    private void DrawTriangles(BakedPhysicsMesh baked, Color color)
    {
        for (int i = 0; i < baked.TriangleCount; i++)
        {
            baked.GetTriangle(i, out Float3 a, out Float3 b, out Float3 c);
            a += Center;
            b += Center;
            c += Center;
            Debug.DrawLine(a, b, color);
            Debug.DrawLine(b, c, color);
            Debug.DrawLine(c, a, color);
        }
    }

    private void DrawHull(BakedPhysicsMesh baked, Color color)
    {
        if (baked.Hull is not { } hull) return;

        // The hull is stored around its centre of mass.
        PhysicsDebugger.DrawHull(hull.Hull, hull.Center + Center.ToNumerics(), color);
    }
}
