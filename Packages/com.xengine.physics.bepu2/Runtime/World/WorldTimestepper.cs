// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using BepuPhysics;

using BepuUtilities;

namespace XEngine.Bepu2;

/// <summary>
/// The simulation's default order of stages, with sleeping made optional and a place for the event dispatcher to see
/// which bodies are awake right before pairs are tested.
/// </summary>
internal sealed class WorldTimestepper : ITimestepper
{
    private readonly PhysicsWorld _world;

    public WorldTimestepper(PhysicsWorld world) => _world = world;

    public event TimestepperStageHandler? BeforeCollisionDetection;
    public event TimestepperStageHandler? CollisionsDetected;

    public void Timestep(Simulation simulation, float dt, IThreadDispatcher? threadDispatcher = null)
    {
        if (_world.AllowSleep) simulation.Sleep(threadDispatcher);

        simulation.PredictBoundingBoxes(dt, threadDispatcher);
        _world.Events.MarkTestedPairs(simulation);
        BeforeCollisionDetection?.Invoke(dt, threadDispatcher!);

        simulation.CollisionDetection(dt, threadDispatcher);
        CollisionsDetected?.Invoke(dt, threadDispatcher!);

        simulation.Solve(dt, threadDispatcher);
        _world.FinishContacts();
        simulation.IncrementallyOptimizeDataStructures(threadDispatcher);
    }
}
