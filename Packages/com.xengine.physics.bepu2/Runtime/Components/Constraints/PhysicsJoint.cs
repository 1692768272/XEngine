// This file is part of the XEngine Game Engine
// Licensed under the MIT License. See the LICENSE file in the project root for details.

namespace XEngine.Bepu2;

/// <summary>
/// Base class for composite joints that are made up of multiple constraints.
/// </summary>
/// <remarks>
/// <see cref="PhysicsConstraint.Active"/> and the starting state work for the joint as a whole. The parts are
/// available from <see cref="PhysicsConstraint.GetConstraintHandles"/>.
/// </remarks>
public abstract class PhysicsJoint : PhysicsConstraint
{
}
