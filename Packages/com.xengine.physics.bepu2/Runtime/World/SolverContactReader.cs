// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Numerics;
using System.Runtime.CompilerServices;

using BepuPhysics;
using BepuPhysics.Constraints.Contact;

using BepuUtilities;

namespace XEngine.Bepu2;

/// <summary>
/// Reads the solved contacts of one pair out of the solver. The package uses this one type for every purpose, because
/// each further type would make the compiler generate the simulation's accessors again.
/// </summary>
internal struct SolverContactReader : ISolverContactPrestepAndImpulsesExtractor
{
    [InlineArray(MaximumContactCount)]
    private struct Slots<T> { private T _first; }

    /// <summary>The simulation merges the contacts of a pair of bodies down to four.</summary>
    public const int MaximumContactCount = 4;

    public int Count;
    private Slots<float> _pushes;
    private Slots<Vector3> _impulses, _offsets, _normals;

    /// <summary>Impulse along the contact normal in the last substep.</summary>
    public readonly float Push(int contact) => _pushes[contact];

    /// <summary>
    /// Whole impulse on body A in the last substep, friction included. A convex pair has one friction for all of its
    /// contacts; it is reported with the first one.
    /// </summary>
    public readonly Vector3 Impulse(int contact) => _impulses[contact];

    /// <summary>Position relative to body A, in world orientation.</summary>
    public readonly Vector3 Offset(int contact) => _offsets[contact];

    /// <summary>Points from body B to body A.</summary>
    public readonly Vector3 Normal(int contact) => _normals[contact];

    public void ConvexOneBody<TPrestep, TImpulses>(ref TPrestep prestep, ref TImpulses impulses)
        where TPrestep : struct, IConvexContactPrestep<TPrestep>
        where TImpulses : struct, IConvexContactAccumulatedImpulses<TImpulses>
        => ReadConvex(ref prestep, ref impulses);

    public void ConvexTwoBody<TPrestep, TImpulses>(ref TPrestep prestep, ref TImpulses impulses)
        where TPrestep : struct, ITwoBodyConvexContactPrestep<TPrestep>
        where TImpulses : struct, IConvexContactAccumulatedImpulses<TImpulses>
        => ReadConvex(ref prestep, ref impulses);

    public void NonconvexOneBody<TPrestep, TImpulses>(ref TPrestep prestep, ref TImpulses impulses)
        where TPrestep : struct, INonconvexContactPrestep<TPrestep>
        where TImpulses : struct, INonconvexContactAccumulatedImpulses<TImpulses>
        => ReadNonconvex(ref prestep, ref impulses);

    public void NonconvexTwoBody<TPrestep, TImpulses>(ref TPrestep prestep, ref TImpulses impulses)
        where TPrestep : struct, ITwoBodyNonconvexContactPrestep<TPrestep>
        where TImpulses : struct, INonconvexContactAccumulatedImpulses<TImpulses>
        => ReadNonconvex(ref prestep, ref impulses);

    private void ReadConvex<TPrestep, TImpulses>(ref TPrestep prestep, ref TImpulses impulses)
        where TPrestep : struct, IConvexContactPrestep<TPrestep>
        where TImpulses : struct, IConvexContactAccumulatedImpulses<TImpulses>
    {
        Count = System.Math.Min(TPrestep.ContactCount, MaximumContactCount);
        Vector3Wide.ReadFirst(TPrestep.GetNormal(ref prestep), out Vector3 normal);
        for (int i = 0; i < Count; i++)
        {
            Vector3Wide.ReadFirst(TPrestep.GetContact(ref prestep, i).OffsetA, out Vector3 offset);
            float push = TImpulses.GetPenetrationImpulseForContact(ref impulses, i)[0];
            _offsets[i] = offset;
            _normals[i] = normal;
            _pushes[i] = push;
            _impulses[i] = normal * push;
        }

        ref Vector2Wide friction = ref TImpulses.GetTangentFriction(ref impulses);
        Helpers.BuildOrthonormalBasis(normal, out Vector3 x, out Vector3 y);
        _impulses[0] += x * friction.X[0] + y * friction.Y[0];
    }

    private void ReadNonconvex<TPrestep, TImpulses>(ref TPrestep prestep, ref TImpulses impulses)
        where TPrestep : struct, INonconvexContactPrestep<TPrestep>
        where TImpulses : struct, INonconvexContactAccumulatedImpulses<TImpulses>
    {
        Count = System.Math.Min(TPrestep.ContactCount, MaximumContactCount);
        for (int i = 0; i < Count; i++)
        {
            ref NonconvexContactPrestepData contact = ref TPrestep.GetContact(ref prestep, i);
            ref NonconvexAccumulatedImpulses solved = ref TImpulses.GetImpulsesForContact(ref impulses, i);
            Vector3Wide.ReadFirst(contact.Offset, out Vector3 offset);
            Vector3Wide.ReadFirst(contact.Normal, out Vector3 normal);
            Helpers.BuildOrthonormalBasis(normal, out Vector3 x, out Vector3 y);
            float push = solved.Penetration[0];
            _offsets[i] = offset;
            _normals[i] = normal;
            _pushes[i] = push;
            _impulses[i] = normal * push + x * solved.Tangent.X[0] + y * solved.Tangent.Y[0];
        }
    }
}
