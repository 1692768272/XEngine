// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System.Numerics;
using System.Runtime.CompilerServices;

using BepuPhysics;

using BepuUtilities;
using BepuUtilities.Memory;

using NVector = System.Numerics.Vector;

namespace XEngine.Bepu2;

/// <summary>What acts on one body besides contacts and joints. Indexed by body handle.</summary>
internal struct BodyForces
{
    /// <summary>World space, applied over the whole coming step and cleared after it.</summary>
    public Vector3 Force;
    public float GravityScale;
    public Vector3 Torque;

    /// <summary>1 when the body takes gyroscopic torque, otherwise 0.</summary>
    public float Gyroscopic;
}

/// <summary>The part of <see cref="PoseCallbacks"/> the world changes. The simulation keeps a copy of the struct itself.</summary>
internal sealed class PoseCallbackData
{
    public Vector3 Gravity;
    public Buffer<BodyForces> Forces;

    /// <summary>Whether any body has a force, no gravity, or gyroscopic torque. Without one the loop over lanes is skipped.</summary>
    public bool AnySpecialBody;
}

/// <summary>
/// Adds gravity, accumulated forces and gyroscopic torque to the velocities, once per substep. Runs on worker threads.
/// </summary>
internal struct PoseCallbacks : IPoseIntegratorCallbacks
{
    private readonly PoseCallbackData _data;
    private Bodies _bodies;

    public PoseCallbacks(PoseCallbackData data)
    {
        _data = data;
        _bodies = null!;
    }

    // Without it a body keeps its angular velocity instead of its angular momentum, like in the built-in physics.
    // Bodies that ask for gyroscopic torque get it below, because the simulation only has one mode for all.
    public readonly AngularIntegrationMode AngularIntegrationMode => AngularIntegrationMode.Nonconserving;
    public readonly bool AllowSubstepsForUnconstrainedBodies => true;
    public readonly bool IntegrateVelocityForKinematics => false;

    public void Initialize(Simulation simulation) => _bodies = simulation.Bodies;

    public readonly void PrepareForIntegration(float dt) { }

    public readonly void IntegrateVelocity(Vector<int> bodyIndices, Vector3Wide position, QuaternionWide orientation,
        BodyInertiaWide localInertia, Vector<int> integrationMask, int workerIndex, Vector<float> dt, ref BodyVelocityWide velocity)
    {
        Vector3Wide.Broadcast(_data.Gravity, out Vector3Wide gravity);
        if (!_data.AnySpecialBody)
        {
            velocity.Linear += gravity * dt;
            return;
        }

        Vector3Wide force = default, torque = default;
        Vector<float> gravityScale = default, gyroscopic = default;
        ref Buffer<BodyHandle> handles = ref _bodies.ActiveSet.IndexToHandle;
        for (int lane = 0; lane < Vector<int>.Count; lane++)
        {
            int index = bodyIndices[lane];
            if (index < 0) continue; // unused or kinematic; the caller drops what is written there

            ref BodyForces body = ref _data.Forces[handles[index].Value];
            Vector3Wide.WriteSlot(body.Force, lane, ref force);
            Vector3Wide.WriteSlot(body.Torque, lane, ref torque);
            GatherScatter.Get(ref gravityScale, lane) = body.GravityScale;
            GatherScatter.Get(ref gyroscopic, lane) = body.Gyroscopic;
        }

        velocity.Linear += (gravity * gravityScale + force * localInertia.InverseMass) * dt;

        PoseIntegration.RotateInverseInertia(localInertia.InverseInertiaTensor, orientation, out Symmetric3x3Wide worldInverseInertia);
        Symmetric3x3Wide.TransformWithoutOverlap(torque, worldInverseInertia, out Vector3Wide angularAcceleration);
        velocity.Angular += angularAcceleration * dt;

        if (!NVector.EqualsAll(gyroscopic, Vector<float>.Zero)) ApplyGyroscopicTorque(gyroscopic, orientation, localInertia, dt, ref velocity.Angular);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void ApplyGyroscopicTorque(Vector<float> wanted, in QuaternionWide orientation, in BodyInertiaWide localInertia,
        Vector<float> dt, ref Vector3Wide angularVelocity)
    {
        Vector3Wide changed = angularVelocity;
        PoseIntegration.IntegrateAngularVelocityConserveMomentumWithGyroscopicTorque(orientation, localInertia.InverseInertiaTensor, ref changed, dt);
        Vector<int> mask = NVector.GreaterThan(wanted, Vector<float>.Zero);
        Vector3Wide.ConditionalSelect(mask, changed, angularVelocity, out angularVelocity);
    }
}
