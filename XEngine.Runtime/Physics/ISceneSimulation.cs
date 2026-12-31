// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;

using XEngine.Runtime.Resources;
using XEngine.Vector;

namespace XEngine.Runtime;

/// <summary>
/// An extra per-scene simulation, for example another physics engine from a package, that is stepped next to the
/// built-in physics worlds. Get one with <see cref="Scene.GetOrCreateSimulation{T}"/>; the scene owns it from then on.
/// All members are called on the main thread.
/// </summary>
/// <remarks>
/// <see cref="IDisposable.Dispose"/> is called once, when the scene is disposed and before its GameObjects are.
/// It can arrive while <see cref="Step"/> is still on the stack, because a callback raised by the step may load
/// another scene.
/// </remarks>
public interface ISceneSimulation : IDisposable
{
    /// <summary>Called once, right after construction and before the scene hands the simulation out.</summary>
    void Attach(Scene scene);

    /// <summary>Advances one fixed step: after the built-in worlds, before the components' FixedUpdate.</summary>
    void Step();

    /// <summary>Draws the simulation's debug overlay into the editor viewports through <see cref="Debug"/>.</summary>
    void DrawDebug() { }

    /// <summary>
    /// Finds the nearest collider along a ray. The engine calls this once per colliding particle, so it must not
    /// allocate. <paramref name="direction"/> may have any length; a zero or non-finite one is a miss.
    /// </summary>
    bool Raycast(Float3 origin, Float3 direction, float maxDistance, LayerMask layerMask, out SceneSimulationHit hit)
    {
        hit = default;
        return false;
    }

    /// <summary>Finds the first collider a moving sphere touches. Same rules as <see cref="Raycast"/>.</summary>
    bool SphereCast(Float3 origin, float radius, Float3 direction, float maxDistance, LayerMask layerMask, out SceneSimulationHit hit)
    {
        hit = default;
        return false;
    }
}

/// <summary>A query hit that does not depend on the physics engine that produced it.</summary>
public struct SceneSimulationHit
{
    /// <summary>Distance travelled along the cast, in world units. 0 when the cast starts inside the collider.</summary>
    public float Distance;

    /// <summary>World-space point on the surface that was hit.</summary>
    public Float3 Point;

    /// <summary>World-space surface normal, pointing back towards the caster.</summary>
    public Float3 Normal;

    /// <summary>The object that was hit, or null when the collider has none (built-in terrain).</summary>
    public GameObject? GameObject;
}

/// <summary>
/// Nearest-hit queries over the built-in 3D world and every <see cref="ISceneSimulation"/> of a scene, for features
/// that must react to whatever physics the scene uses. On equal distance the built-in world wins.
/// </summary>
public static class SceneQueries
{
    /// <summary>
    /// Casts a ray and returns the nearest hit. Does not create the built-in world of <paramref name="scene"/>; without
    /// a scene nothing is hit.
    /// </summary>
    public static bool Raycast(Scene? scene, Float3 origin, Float3 direction, float maxDistance, LayerMask layerMask,
        out SceneSimulationHit hit)
    {
        hit = default;
        RaycastHit builtIn = default;
        bool found = scene?.ExistingPhysics?.Raycast(origin, direction, out builtIn, maxDistance, layerMask) == true;
        if (found)
            hit = new SceneSimulationHit
            {
                Distance = builtIn.Distance,
                Point = builtIn.Point,
                Normal = builtIn.Normal,
                GameObject = builtIn.Transform?.GameObject,
            };

        List<ISceneSimulation>? simulations = scene?.Simulations;
        for (int i = 0; simulations != null && i < simulations.Count; i++)
            if (simulations[i].Raycast(origin, direction, maxDistance, layerMask, out SceneSimulationHit candidate)
                && (!found || candidate.Distance < hit.Distance))
            {
                hit = candidate;
                found = true;
            }

        return found;
    }

    /// <summary>Casts a sphere and returns the nearest hit. Same rules as <see cref="Raycast"/>.</summary>
    public static bool SphereCast(Scene? scene, Float3 origin, float radius, Float3 direction, float maxDistance,
        LayerMask layerMask, out SceneSimulationHit hit)
    {
        hit = default;
        ShapeCastHit builtIn = default;
        bool found = scene?.ExistingPhysics?.SphereCast(origin, radius, direction, maxDistance, out builtIn, layerMask) == true;
        if (found)
            hit = new SceneSimulationHit
            {
                Distance = builtIn.Distance,
                Point = builtIn.HitPoint,
                Normal = builtIn.Normal,
                GameObject = builtIn.Transform?.GameObject,
            };

        List<ISceneSimulation>? simulations = scene?.Simulations;
        for (int i = 0; simulations != null && i < simulations.Count; i++)
            if (simulations[i].SphereCast(origin, radius, direction, maxDistance, layerMask, out SceneSimulationHit candidate)
                && (!found || candidate.Distance < hit.Distance))
            {
                hit = candidate;
                found = true;
            }

        return found;
    }
}
