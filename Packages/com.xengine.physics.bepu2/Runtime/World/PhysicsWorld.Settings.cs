// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;

using XEngine.Runtime;
using XEngine.Vector;

namespace XEngine.Bepu2;

// Every setting is inherited until it is assigned here, so Project Settings > Physics applies to both engines. The
// inherited values are read on every use, because the project settings are written after a scene is created.
public sealed partial class PhysicsWorld
{
    private Float3? _gravity;
    private int? _solverIterations, _relaxIterations, _substep;
    private bool? _allowSleep, _useMultithreading, _autoSyncTransforms, _enhancedDeterminism;
    private bool? _auxiliaryContactPoints, _persistentContactManifold, _queriesHitTriggers;
    private float? _speculativeRelaxationFactor, _sweepVelocityThreshold, _bounceThreshold;
    private PhysicsThreadModel? _threadModel;
    private PhysicsMaterial? _defaultMaterial;
    private bool _hasDefaultMaterial;

    /// <summary>Acceleration of every body that is <see cref="Rigidbody3D.AffectedByGravity"/>.</summary>
    public Float3 Gravity { get => _gravity ?? _inherited.Gravity; set => _gravity = value; }

    /// <summary>Solver passes per substep. More make stacks and chains of joints stiffer.</summary>
    public int SolverIterations { get => _solverIterations ?? _inherited.SolverIterations; set => _solverIterations = value; }

    /// <summary>
    /// Passes that take back the speed with which overlapping bodies were pushed apart, in steps where something
    /// overlaps noticeably. With 0 such bodies hop.
    /// </summary>
    public int RelaxIterations { get => _relaxIterations ?? _inherited.RelaxIterations; set => _relaxIterations = value; }

    /// <summary>Into how many parts the solver divides a step. More help more than <see cref="SolverIterations"/> does.</summary>
    public int Substep { get => _substep ?? _inherited.Substep; set => _substep = value; }

    /// <summary>Whether resting bodies may fall asleep. Turning it off does not wake those that already do.</summary>
    public bool AllowSleep { get => _allowSleep ?? _inherited.AllowSleep; set => _allowSleep = value; }

    /// <summary>
    /// Whether a step may use worker threads. It only does when enough bodies are awake to be worth it, and never in a
    /// browser.
    /// </summary>
    public bool UseMultithreading { get => _useMultithreading ?? _inherited.UseMultithreading; set => _useMultithreading = value; }

    /// <summary>
    /// Whether Transform edits reach the simulation before each query. When false they do so with the next step or the
    /// next frame, whichever comes first, or when you call <see cref="SyncTransforms"/>.
    /// </summary>
    public bool AutoSyncTransforms { get => _autoSyncTransforms ?? _inherited.AutoSyncTransforms; set => _autoSyncTransforms = value; }

    /// <summary>
    /// Makes steps on several threads repeatable at some cost. Holds for the same machine and the same order of
    /// changes; a single thread is always repeatable.
    /// </summary>
    public bool EnhancedDeterminism { get => _enhancedDeterminism ?? _inherited.EnhancedDeterminism; set => _enhancedDeterminism = value; }

    /// <summary>No effect here: worker threads always wait between steps.</summary>
    public PhysicsThreadModel ThreadModel { get => _threadModel ?? _inherited.ThreadModel; set => _threadModel = value; }

    /// <summary>No effect here: contacts are complete without extra points.</summary>
    public bool EnableAuxiliaryContactPoints { get => _auxiliaryContactPoints ?? _inherited.EnableAuxiliaryContactPoints; set => _auxiliaryContactPoints = value; }

    /// <summary>No effect here: contacts always start from the impulses of the last step.</summary>
    public bool PersistentContactManifold { get => _persistentContactManifold ?? _inherited.PersistentContactManifold; set => _persistentContactManifold = value; }

    /// <summary>No effect here: predicted contacts stop a body exactly at the surface.</summary>
    public float SpeculativeRelaxationFactor { get => _speculativeRelaxationFactor ?? _inherited.SpeculativeRelaxationFactor; set => _speculativeRelaxationFactor = value; }

    /// <summary>
    /// Relative speed from which a <see cref="CollisionDetectionMode.ContinuousSpeculative"/> body predicts contacts
    /// as far ahead as it moves in a step. Below it such a body behaves like a discrete one, which keeps it from
    /// tripping over edges it only passes. A collider can set its own with <see cref="Collider.SweepVelocityThreshold"/>.
    /// </summary>
    public float SweepVelocityThreshold { get => _sweepVelocityThreshold ?? _inherited.SweepVelocityThreshold; set => _sweepVelocityThreshold = value; }

    /// <summary>
    /// Approach speed a contact must exceed before it bounces at all. Without it a bouncy body would never come to rest.
    /// </summary>
    public float BounceThreshold { get => _bounceThreshold ?? _inherited.BounceThreshold; set => _bounceThreshold = value; }

    /// <summary>
    /// The material of colliders without one of their own. With none here either, they use the friction and
    /// restitution of their <see cref="Rigidbody3D"/>.
    /// </summary>
    public PhysicsMaterial? DefaultMaterial
    {
        get => _hasDefaultMaterial ? _defaultMaterial : _inherited.DefaultMaterial;
        set
        {
            _defaultMaterial = value;
            _hasDefaultMaterial = true;
        }
    }

    /// <summary>
    /// Whether queries report trigger colliders, unless a call passes its own <see cref="QueryTriggerInteraction"/>.
    /// </summary>
    public bool QueriesHitTriggers { get => _queriesHitTriggers ?? _inherited.QueriesHitTriggers; set => _queriesHitTriggers = value; }

    // The values of the step in progress, for worker threads.
    internal float StepSweepVelocityThreshold { get; private set; }
    internal float StepBounceThreshold { get; private set; }
    internal float StepDuration { get; private set; }

    /// <summary>Number of substeps of the step in progress, or of the next one.</summary>
    internal int SubstepCount => Math.Max(1, Substep);

    /// <summary>Duration of one substep.</summary>
    internal float SubstepDuration => Time.FixedDeltaTime / SubstepCount;

    private void ApplySettings(float dt)
    {
        Float3 gravity = Gravity;
        _poseData.Gravity = float.IsFinite(gravity.X + gravity.Y + gravity.Z) ? gravity.ToNumerics() : default;

        // Accumulated impulses are per substep; with another duration the old ones would be a wrong first guess.
        int substeps = SubstepCount;
        float duration = dt / substeps;
        if (_lastSubstepDuration > 0f && duration != _lastSubstepDuration)
            _simulation.Solver.ScaleAccumulatedImpulses(duration / _lastSubstepDuration);
        _lastSubstepDuration = duration;
        RetuneJoints(duration);

        _simulation.Solver.SubstepCount = substeps;
        _simulation.Solver.VelocityIterationCount = Math.Max(1, SolverIterations);
        _simulation.Deterministic = EnhancedDeterminism;
        if (StepDuration > 0f && dt != StepDuration)
            for (int i = 0; i < _bodies.Count; i++)
                _bodies[i].RescaleActivity(dt / StepDuration);
        StepDuration = dt;
        StepSweepVelocityThreshold = SweepVelocityThreshold;
        StepBounceThreshold = Math.Max(0f, BounceThreshold);
    }

    private float _lastSubstepDuration;
}
