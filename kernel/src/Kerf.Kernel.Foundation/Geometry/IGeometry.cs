// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Geometry;

/// <summary>
/// A geometric value that an intersection of values can give: a <see cref="Point3D"/>, an <see cref="Axis3D"/>, a
/// <see cref="Frame3D"/> or a <see cref="Kerf.Topology.Placement"/> (the modelling layer's <c>Intersect</c> extensions give
/// them). Such a result is one of several kinds, to pattern-match: <c>if (a.Intersect(b) is Point3D point) ...</c>.
/// </summary>
public interface IGeometry
{
}
