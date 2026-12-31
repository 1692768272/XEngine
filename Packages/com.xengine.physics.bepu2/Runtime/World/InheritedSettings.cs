// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using XEngine.Runtime;
using XEngine.Runtime.Resources;
using XEngine.Vector;

namespace XEngine.Bepu2;

/// <summary>
/// The settings a world uses until it is given its own: those of the scene's built-in world if there is one, because a
/// script may have changed them, or else Project Settings > Physics.
/// </summary>
/// <remarks>Reading them does not create the built-in world, which would then be stepped for nothing.</remarks>
internal readonly struct InheritedSettings(Scene scene)
{
    // The same as in a new built-in world.
    private static readonly ScenePhysicsSettings s_defaults = new()
    {
        Gravity = new Float3(0f, -9.81f, 0f),
        SolverIterations = 8,
        RelaxIterations = 4,
        Substep = 2,
        AllowSleep = true,
        UseMultithreading = true,
        AutoSyncTransforms = true,
        EnhancedDeterminism = false,
        ThreadModel = PhysicsThreadModel.Regular,
        EnableAuxiliaryContactPoints = true,
        PersistentContactManifold = true,
        SpeculativeRelaxationFactor = 0.9f,
        SweepVelocityThreshold = 10f,
        BounceThreshold = 1f,
        QueriesHitTriggers = true,
        DefaultMaterial = null,
    };

    private XEngine.Runtime.PhysicsWorld? World => scene.ExistingPhysics;
    private ScenePhysicsSettings Settings => scene.PhysicsSettings ?? s_defaults;

    public Float3 Gravity => World?.Gravity ?? Settings.Gravity;
    public int SolverIterations => World?.SolverIterations ?? Settings.SolverIterations;
    public int RelaxIterations => World?.RelaxIterations ?? Settings.RelaxIterations;
    public int Substep => World?.Substep ?? Settings.Substep;
    public bool AllowSleep => World?.AllowSleep ?? Settings.AllowSleep;
    public bool UseMultithreading => World?.UseMultithreading ?? Settings.UseMultithreading;
    public bool AutoSyncTransforms => World?.AutoSyncTransforms ?? Settings.AutoSyncTransforms;
    public bool EnhancedDeterminism => World?.EnhancedDeterminism ?? Settings.EnhancedDeterminism;
    public PhysicsThreadModel ThreadModel => World?.ThreadModel ?? Settings.ThreadModel;
    public bool EnableAuxiliaryContactPoints => World?.EnableAuxiliaryContactPoints ?? Settings.EnableAuxiliaryContactPoints;
    public bool PersistentContactManifold => World?.PersistentContactManifold ?? Settings.PersistentContactManifold;
    public float SpeculativeRelaxationFactor => World?.SpeculativeRelaxationFactor ?? Settings.SpeculativeRelaxationFactor;
    public float SweepVelocityThreshold => World?.SweepVelocityThreshold ?? Settings.SweepVelocityThreshold;
    public float BounceThreshold => World?.BounceThreshold ?? Settings.BounceThreshold;
    public bool QueriesHitTriggers => World?.QueriesHitTriggers ?? Settings.QueriesHitTriggers;
    public PhysicsMaterial? DefaultMaterial => World is { } world ? world.DefaultMaterial : Settings.DefaultMaterial;
}
