// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Reflection;

using XEngine.Runtime;

namespace XEngine.Bepu2;

/// <summary>
/// Base class for scripts that want this package's physics callbacks. The methods are those of
/// <see cref="MonoBehaviour"/> with this package's types; the ones of <see cref="MonoBehaviour"/> itself only report
/// the built-in physics.
/// </summary>
// The override scan below reads the public methods of the concrete type, so the trimmer has to keep them.
[DynamicallyAccessedMembers(DynamicallyAccessedMemberTypes.PublicMethods)]
public abstract class PhysicsBehaviour : MonoBehaviour
{
    private static readonly Dictionary<Type, PhysicsCallbacks> s_callbacks = [];

    [OnAssemblyUnload]
    internal static void ClearCallbackCache() => s_callbacks.Clear();

    /// <summary>
    /// Called on the first physics step in which another collider starts overlapping a trigger collider on this
    /// GameObject, or a trigger starts overlapping one of its colliders.
    /// </summary>
    /// <param name="other">The other collider.</param>
    public virtual void OnTriggerEnter(Collider other) { }

    /// <summary>
    /// Called on every physics step in which the overlap continues, including the step it started on and while both
    /// sides sleep.
    /// </summary>
    /// <param name="other">The other collider.</param>
    public virtual void OnTriggerStay(Collider other) { }

    /// <summary>
    /// Called on the physics step in which the overlap ends, also because either collider was disabled or destroyed.
    /// </summary>
    /// <param name="other">The other collider. It may be destroyed already.</param>
    public virtual void OnTriggerExit(Collider other) { }

    /// <summary>
    /// Called on the first physics step in which a collider on this GameObject starts touching another.
    /// </summary>
    /// <param name="collision">Details of the collision. Pooled and reused, so copy out anything you
    /// need to keep past this callback.</param>
    public virtual void OnCollisionEnter(Collision collision) { }

    /// <summary>
    /// Called on every physics step in which a collider on this GameObject keeps touching another, including the step
    /// they started touching on and while both sides sleep.
    /// </summary>
    /// <param name="collision">Details of the collision. Pooled and reused, so copy out anything you
    /// need to keep past this callback.</param>
    public virtual void OnCollisionStay(Collision collision) { }

    /// <summary>
    /// Called on the physics step in which a collider on this GameObject stops touching another, also because either
    /// collider was disabled or destroyed.
    /// </summary>
    /// <param name="collision">Details of the collision. It has no contact points, because the colliders no longer
    /// touch.</param>
    public virtual void OnCollisionExit(Collision collision) { }

    /// <summary>
    /// Called while a <see cref="CharacterController"/> on this GameObject moves and hits a collider.
    /// </summary>
    public virtual void OnControllerColliderHit(ControllerColliderHit hit) { }

    /// <summary>
    /// Tells the colliders around this component that somebody listens now. When you override this, call the base method.
    /// </summary>
    public override void OnAddedToScene()
    {
        if (Callbacks == PhysicsCallbacks.None) return;
        Collider.RefreshListenersAround(GameObject);
    }

    /// <summary>The callbacks this component's type overrides.</summary>
    internal PhysicsCallbacks Callbacks => _callbacks ??= FindCallbacks(GetType());

    [XEngine.Echo.SerializeIgnore]
    private PhysicsCallbacks? _callbacks;

    private static PhysicsCallbacks FindCallbacks([DynamicallyAccessedMembers(DynamicallyAccessedMemberTypes.PublicMethods)] Type type)
    {
        if (s_callbacks.TryGetValue(type, out PhysicsCallbacks callbacks)) return callbacks;

        foreach (MethodInfo method in type.GetMethods(BindingFlags.Instance | BindingFlags.Public))
        {
            if (method.DeclaringType == typeof(PhysicsBehaviour) || method.GetBaseDefinition().DeclaringType != typeof(PhysicsBehaviour)) continue;
            callbacks |= method.Name switch
            {
                nameof(OnTriggerEnter) => PhysicsCallbacks.TriggerEnter,
                nameof(OnTriggerStay) => PhysicsCallbacks.TriggerStay,
                nameof(OnTriggerExit) => PhysicsCallbacks.TriggerExit,
                nameof(OnCollisionEnter) => PhysicsCallbacks.CollisionEnter,
                nameof(OnCollisionStay) => PhysicsCallbacks.CollisionStay,
                nameof(OnCollisionExit) => PhysicsCallbacks.CollisionExit,
                _ => PhysicsCallbacks.None,
            };
        }

        s_callbacks[type] = callbacks;
        return callbacks;
    }

    /// <summary>Gated and isolated like the engine's own callbacks: play mode or <c>[ExecuteAlways]</c> only.</summary>
    internal void RaiseTrigger(PhysicsEventPhase phase, Collider other)
    {
        if (!ShouldExecuteGameplay) return;
        try
        {
            switch (phase)
            {
                case PhysicsEventPhase.Enter: OnTriggerEnter(other); break;
                case PhysicsEventPhase.Stay: OnTriggerStay(other); break;
                case PhysicsEventPhase.Exit: OnTriggerExit(other); break;
            }
        }
        catch (Exception ex)
        {
            Debug.LogError($"[{Name}/{GetType().Name}] OnTrigger{phase}() threw: {ex.Message}\n{ex.StackTrace}");
        }
    }

    /// <inheritdoc cref="RaiseTrigger"/>
    internal void RaiseCollision(PhysicsEventPhase phase, Collision collision)
    {
        if (!ShouldExecuteGameplay) return;
        try
        {
            switch (phase)
            {
                case PhysicsEventPhase.Enter: OnCollisionEnter(collision); break;
                case PhysicsEventPhase.Stay: OnCollisionStay(collision); break;
                case PhysicsEventPhase.Exit: OnCollisionExit(collision); break;
            }
        }
        catch (Exception ex)
        {
            Debug.LogError($"[{Name}/{GetType().Name}] OnCollision{phase}() threw: {ex.Message}\n{ex.StackTrace}");
        }
    }
}
