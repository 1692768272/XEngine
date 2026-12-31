// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

namespace XEngine.Bepu2;

/// <summary>
/// What a body or static of the simulation stands for. Kept in arrays indexed by handle, which worker threads read
/// during a step and nobody writes until it is over.
/// </summary>
internal struct CollidableEntry
{
    /// <summary>The collider that owns the whole shape, or null when several do.</summary>
    public ColliderBinding? Single;

    /// <summary>The collider of each child, when several colliders share the shape.</summary>
    public ColliderBinding[]? Children;

    /// <summary>Instance id of the rigidbody, or 0 for static geometry without one.</summary>
    public int BodyId;

    public bool HasTriggers;
    public bool HasSolids;
    public bool ReportsCollisions;

    /// <summary>Margin within which contacts are predicted for slow pairs.</summary>
    public float ContactMargin;

    /// <summary>Whether the body predicts contacts as far ahead as it moves.</summary>
    public bool Speculative;

    /// <inheritdoc cref="BuiltShape.HasTriangles"/>
    public bool HasTriangles;

    /// <summary>The lowest sweep threshold any of the colliders sets for itself, or 0 when none does.</summary>
    public float SweepVelocityThreshold;

    /// <summary>The step in which <see cref="ContactEvents"/> last enlarged the body's bounds.</summary>
    public int GrownInStep;

    public readonly bool Exists => Single != null || Children != null;

    public readonly ColliderBinding Resolve(int childIndex) => Single ?? Children![childIndex];

    /// <summary>Recomputes the summary after a property of one of the colliders changed.</summary>
    public void Summarize()
    {
        HasTriggers = HasSolids = ReportsCollisions = false;
        SweepVelocityThreshold = 0f;
        if (Single != null)
        {
            Include(Single);
            return;
        }
        for (int i = 0; Children != null && i < Children.Length; i++)
            if (i == 0 || Children[i] != Children[i - 1])
                Include(Children[i]);
    }

    private void Include(ColliderBinding binding)
    {
        HasTriggers |= binding.IsTrigger;
        HasSolids |= !binding.IsTrigger;
        ReportsCollisions |= binding.ReportsCollisions;
        if (binding.SweepVelocityThreshold > 0f && (SweepVelocityThreshold == 0f || binding.SweepVelocityThreshold < SweepVelocityThreshold))
            SweepVelocityThreshold = binding.SweepVelocityThreshold;
    }
}
