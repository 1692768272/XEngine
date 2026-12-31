// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Threading;

using BepuPhysics;

using BepuUtilities;
using BepuUtilities.Memory;

using XEngine.Runtime;
using XEngine.Runtime.Resources;

namespace XEngine.Bepu2;

/// <summary>
/// The Bepu simulation of one scene. Get it with <see cref="Of"/>; the scene creates it on first use, steps it with
/// the fixed update and disposes it with itself.
/// </summary>
/// <remarks>
/// It lives next to the scene's built-in world and knows nothing of it: colliders of the two never meet. After the
/// scene is gone every call on this object or on the components that were in it does nothing.
/// </remarks>
public sealed partial class PhysicsWorld : ISceneSimulation
{
    // Worlds start small and grow, because most scenes have few bodies and every scene of a project gets one.
    private static SimulationAllocationSizes InitialSizes => new(64, 64, 8, 64, 8, 16, 8);

    private Scene _scene = null!;
    private InheritedSettings _inherited;
    private Simulation _simulation = null!;
    private BufferPool _pool = null!;
    private PoseCallbackData _poseData = null!;
    private ShapeBuilder _builder = null!;
    private ContactRelaxation _relaxation = null!;
    private readonly RestitutionPass _restitution = new();
    private SurfaceGuard _surfaceGuard = null!;

    private bool _disposed, _tornDown;
    private bool _stepping;        // from the first callback of a step to the last
    private bool _inTimestep;      // while the simulation itself runs
    private bool _relaxes;
    private int _workerCount = 1;

    /// <summary>Event triggered before each physics step, with its duration.</summary>
    public event Action<float>? PreStep;

    /// <summary>Event triggered after each physics step and before collision callbacks.</summary>
    public event Action<float>? PostStep;

    /// <summary>
    /// Event triggered before each physics substep, with the substep's duration (FixedDeltaTime / <see cref="Substep"/>).
    /// Use this for force models that need the velocity after each substep, such as tyres.
    /// </summary>
    /// <remarks>
    /// Velocities are current; the poses of bodies are those of the previous substep. Creating, removing or waking
    /// something in here takes effect after the step.
    /// </remarks>
    public event Action<float>? PreSubStep;

    /// <summary>The world of a scene, created on first use.</summary>
    public static PhysicsWorld Of(Scene scene)
    {
        ArgumentNullException.ThrowIfNull(scene);
        return scene.GetOrCreateSimulation<PhysicsWorld>();
    }

    /// <summary>The scene this world belongs to.</summary>
    public Scene Scene => _scene;

    /// <summary>
    /// The underlying simulation, for features this package does not wrap. Do not add or remove bodies or statics that
    /// belong to components. Null after the scene was disposed.
    /// </summary>
    public Simulation Simulation => _simulation;

    /// <summary>The memory pool of <see cref="Simulation"/>. Not thread safe.</summary>
    public BufferPool Pool => _pool;

    /// <summary>False once the scene is gone. Everything else checks this and then does nothing.</summary>
    internal bool IsAlive => !_disposed;

    /// <summary>
    /// True while the simulation itself runs. Its structure must not change then: changes are queued and carried out
    /// after the step.
    /// </summary>
    internal bool IsInTimestep => _inTimestep;

    /// <summary>Index of the substep in progress, or -1 outside of <see cref="PreSubStep"/> and the solver.</summary>
    internal int CurrentSubstep { get; private set; } = -1;

    /// <summary>Counts the steps of this world, starting with 1 for the first.</summary>
    internal int StepIndex { get; private set; }

    /// <summary>How many touching pairs a worker asks for at a time, so that they seldom write the same counter.</summary>
    internal const int PairBlock = 256;

    private int _grantedPairs;
    private volatile bool _hasDroppedPairs;

    internal ContactEvents Events { get; private set; } = null!;
    internal WorkerContacts[] Workers { get; private set; } = null!;

    /// <summary>Memory for the shapes that queries cast.</summary>
    internal CastShapeCache CastShapes { get; private set; } = null!;

    void ISceneSimulation.Attach(Scene scene)
    {
        _scene = scene;
        _inherited = new InheritedSettings(scene);
        Events = new ContactEvents(this);
        Workers = WorkerContacts.CreateAll(PhysicsThreads.MaximumThreadCount);
        PhysicsThreads.AddWorld();
        CreateSimulation();
    }

    private void CreateSimulation()
    {
        _pool = new BufferPool();
        _poseData = new PoseCallbackData();
        _simulation = Simulation.Create(_pool, new NarrowPhaseCallbacks(this), new PoseCallbacks(_poseData),
            new SolveDescription(Math.Max(1, SolverIterations), SubstepCount), new WorldTimestepper(this), InitialSizes);
        _simulation.Solver.Register<AxisLock>();
        HeightfieldContacts.Register(_simulation);
        _simulation.Solver.Register<AxisPairMotor>();
        _simulation.Solver.Register<HingeDrive>();
        _simulation.Solver.Register<TwistRange>();
        _simulation.Solver.Register<ConeRange>();
        _simulation.Solver.Register<LinearDrive>();
        _simulation.Solver.SubstepStarted += OnSubstepStarted;
        _simulation.Solver.SubstepEnded += OnSubstepEnded;

        // By default only one percent of the bodies is looked at per step, which leaves a settled scene awake for seconds.
        _simulation.Sleeper.TestedFractionPerFrame = 1f;
        _simulation.Sleeper.TargetSleptFraction = 1f;
        _simulation.Sleeper.TargetTraversedFraction = 1f;

        _builder = new ShapeBuilder(this, _simulation, _pool);
        _relaxation = new ContactRelaxation(_simulation, _pool);
        _surfaceGuard = new SurfaceGuard(this);
        CreateQueries();
        _lastSubstepDuration = 0f;
    }

    /// <summary>
    /// Ends the world. A callback of a step can load another scene, which disposes this one while the step is still on
    /// the stack; the memory is then released when the step returns.
    /// </summary>
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        if (!_stepping) TearDown();
    }

    private void TearDown()
    {
        if (_tornDown) return;
        _tornDown = true;

        Events.Clear();
        foreach (WorkerContacts worker in Workers) worker.Reset();
        DropObjects();

        _simulation.Dispose();
        _pool.Clear();
        _simulation = null!;
        PhysicsThreads.RemoveWorld();
        PreStep = PostStep = PreSubStep = null;
    }

    /// <summary>
    /// Removes everything from the world. Components that were in it stay without effect until they are enabled again.
    /// No callbacks are raised.
    /// </summary>
    public void Clear()
    {
        if (!IsAlive || _stepping)
        {
            if (_stepping) Debug.LogError("[Physics] PhysicsWorld.Clear was called during a step and is ignored.");
            return;
        }

        Events.Clear();
        DropObjects();
        _simulation.Dispose();
        _pool.Clear();
        CreateSimulation();
    }

    /// <summary>Advances the world by one fixed step. The scene calls this; only call it for a world you drive yourself.</summary>
    public void Update() => Step();

    /// <inheritdoc cref="Update"/>
    public void Step()
    {
        if (!IsAlive) return;
        if (_stepping)
        {
            Debug.LogErrorOnce("Physics.NestedStep", "[Physics] A physics callback tried to step the world it was called from. The call is ignored.");
            return;
        }

        float dt = Time.FixedDeltaTime;
        if (!(dt > 0f) || !float.IsFinite(dt)) return;

        WakeAfterMatrixChange();
        SyncTransforms();
        Flush();
        if (IsIdle) return;

        _stepping = true;
        try
        {
            RunStep(dt);
        }
        finally
        {
            _stepping = false;
            if (_disposed) TearDown();
        }
    }

    /// <summary>
    /// Nothing moves, nothing touches and nobody asked to be called each step. A scene in which everything sleeps
    /// costs nothing but the check for edited transforms.
    /// </summary>
    private bool IsIdle => _simulation.Bodies.ActiveSet.Count == 0 && !Events.HasPairs
                           && PreStep == null && PostStep == null && PreSubStep == null;

    private void RunStep(float dt)
    {
        StepIndex++;
        ApplySettings(dt);
        InvokeStepEvent(PreStep, dt, nameof(PreStep));
        if (!IsAlive) return;

        // Subscribers may have moved, created or removed something.
        SyncTransforms();
        Flush();
        PrepareBodies();

        IThreadDispatcher? dispatcher = UseMultithreading && PhysicsThreads.Available
                                        && _simulation.Bodies.ActiveSet.Count >= PhysicsThreads.MinimumBodies
            ? PhysicsThreads.Dispatcher
            : null;
        _workerCount = dispatcher?.ThreadCount ?? 1;
        WorkerContacts.Prepare(Workers, _workerCount);
        _grantedPairs = 0;
        _hasDroppedPairs = false;

        _inTimestep = true;
        try
        {
            _simulation.Timestep(dt, dispatcher);
        }
        finally
        {
            _inTimestep = false;
            _boundsAreCurrent = false;
            CurrentSubstep = -1;
        }

        FinishBodies();
        ReportDroppedPairs();
        Events.Collect(_simulation, Workers, _workerCount);
        if (!IsAlive) return;

        InvokeStepEvent(PostStep, dt, nameof(PostStep));
        if (IsAlive) Events.Dispatch();
    }

    /// <summary>Lets a worker of this step count more touching pairs. False once the limit is reached.</summary>
    internal bool TryGrantPairs(int count)
    {
        // What the workers have not used of their last blocks comes on top. Looking first keeps the counter from running
        // over when millions of pairs are turned away.
        if (Volatile.Read(ref _grantedPairs) >= ContactTuning.MaximumContactPairs + _workerCount * PairBlock)
        {
            _hasDroppedPairs = true;
            return false;
        }
        Interlocked.Add(ref _grantedPairs, count);
        return true;
    }

    private void ReportDroppedPairs()
    {
        if (_hasDroppedPairs)
            Debug.LogErrorOnce("Physics.ContactPairs",
                $"[Physics] More than {ContactTuning.MaximumContactPairs} pairs of bodies touch at once, usually because many were created at the same place. The contacts beyond that are ignored.");
    }

    // Both run on the calling thread while the workers wait, so they may touch velocities but not add or remove anything.
    private void OnSubstepStarted(int substep)
    {
        CurrentSubstep = substep;
        if (PreSubStep != null) InvokeStepEvent(PreSubStep, _lastSubstepDuration, nameof(PreSubStep));
    }

    private void OnSubstepEnded(int substep)
    {
        if (substep == 0) _relaxes = RelaxIterations > 0 && AnyDeepContact();
        if (_relaxes) _relaxation.Accumulate(substep);
        RestitutionPass.MarkPushing(_simulation, Workers, _workerCount);
        ClearLockedVelocities();
    }

    private bool AnyDeepContact()
    {
        for (int i = 0; i < _workerCount; i++)
            if (Workers[i].HasDeepContact)
                return true;
        return false;
    }

    /// <summary>What the solver leaves to do for contacts, after the bodies have moved for the last time.</summary>
    internal void FinishContacts()
    {
        _surfaceGuard.Apply(Workers, _workerCount);
        if (_relaxes) _relaxation.Apply(RelaxIterations, _lastSubstepDuration);
        _restitution.Apply(_simulation, Workers, _workerCount, _simulation.Deterministic);
        ClearLockedVelocities();
    }

    /// <summary>
    /// A throwing subscriber must neither unwind through the solver nor keep the other subscribers from running.
    /// </summary>
    private static void InvokeStepEvent(Action<float>? subscribers, float deltaTime, string stage)
    {
        if (subscribers == null) return;
        foreach (Action<float> subscriber in Delegate.EnumerateInvocationList(subscribers))
        {
            try { subscriber(deltaTime); }
            catch (Exception ex)
            {
                Debug.LogError($"[Physics] {stage} subscriber {subscriber.Method.DeclaringType?.Name}.{subscriber.Method.Name} threw and was skipped: {ex.Message}");
            }
        }
    }

    void ISceneSimulation.DrawDebug() => PhysicsDebugger.Draw(this);
}
