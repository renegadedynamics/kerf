// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>Which measure of a shape mass properties integrate: its edges' length, its faces' area or its volume.</summary>
public enum Dimension
{
    /// <summary>The edges' length (OCCT's <c>BRepGProp::LinearProperties</c>).</summary>
    Length = 1,

    /// <summary>The faces' area (<c>SurfaceProperties</c>).</summary>
    Area = 2,

    /// <summary>The volume the faces bound (<c>VolumeProperties</c>).</summary>
    Volume = 3,
}

/// <summary>How mass properties are integrated (docs/api/measurement.md).</summary>
public sealed record MassOptions
{
    /// <summary>Adaptive integration to a relative 1e-6: the figure, on any face (decision 1879).</summary>
    public static MassOptions Default { get; } = new();

    /// <summary>
    /// More than zero for adaptive integration to this relative error, which is the default, at 1e-6; zero for OCCT's fixed
    /// Gauss integration, which is cheaper on analytic faces and several per cent out on faces bounded by a walked
    /// intersection, or on swept and B-spline faces (more than 20% where a spline has a short span), and said so: the
    /// result carries <c>measurement.accuracy-unchecked</c> where a face isn't a plane, cylinder, cone, sphere or torus or
    /// is bounded by a B-spline or Bézier edge, the figure unchanged (decision 3092); so does a tolerance of 1 or more,
    /// which is measured by the same fixed points (decision 3094). Areas and volumes only: lengths ignore it. The
    /// integration breaks at every knot of a face's surface, its basis and its boundary, and where the boundary crosses the
    /// surface's spans (decision 2978). A face that isn't a plane, cylinder, cone, sphere or torus, and from 1e-3 up, where
    /// OCCT's integration isn't adaptive, every face, is integrated again ten times finer (from 9e-3 up, at 9e-4, where it
    /// adapts; from 1e-3 up the finer is kept where the two agree: decision 3094), and the finer taken where the two differ
    /// by more than this (or 1e-10, where this is finer), centre and
    /// inertia too where they're wanted; the whole is measured again finer where the faces' differences could add up to
    /// more than half of this of the whole (5e-10 where this is finer than 1e-9). Where no integration down to 1e-4 of this
    /// confirms a face, or a face's boundary can't be read, or the whole doesn't settle a thousand times finer, the measure
    /// fails with <c>measurement.accuracy-unconfirmed</c> rather than give a number not known to this precision (decisions
    /// 2456, 2460, 2979, 2980).
    /// </summary>
    public double Tolerance
    {
        get;
        init => field = value >= 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The tolerance must be zero or more.");
    } = 1e-6;

    /// <summary>Count a sub-shape met again (the same face, edge or shell) once.</summary>
    public bool CountSharedSubShapesOnce { get; init; }

    /// <summary>Measure faces and edges that carry a stored mesh on the mesh, whatever <see cref="Tolerance"/> says; the faces
    /// that carry none are measured as <see cref="Tolerance"/> says (decision 2981).</summary>
    public bool UseTriangulation { get; init; }

    /// <summary>For volumes: count only the closed shells.</summary>
    public bool ClosedShellsOnly { get; init; }

    /// <summary>
    /// For volumes: integrate 16 faces or more on several threads (true), or on one (false), the figures the same to the bit
    /// either way; null, the default, follows <see cref="Kerf.ParallelVolumes"/>, which is off unless a scope turns it on. For
    /// one large part on a processor otherwise idle, not for parts built side by side (decision 2092).
    /// </summary>
    public bool? ParallelVolumes { get; init; }
}

/// <summary>
/// A shape's mass properties with density 1, in its own units: its length, area or volume, centre of mass and
/// inertia (OCCT's <c>GProp_GProps</c> and <c>GProp_PrincipalProps</c>).
/// </summary>
public sealed record MassProperties
{
    /// <summary>Which measure these are of.</summary>
    public required Dimension Dimension { get; init; }

    /// <summary>The length, area or volume.</summary>
    public required double Mass { get; init; }

    /// <summary>The centre of mass.</summary>
    public required Point3D CenterOfMass { get; init; }

    /// <summary>The matrix of inertia about the centre of mass, with axes parallel to the world's.</summary>
    public required Matrix3x3 Inertia { get; init; }

    /// <summary>The first moments (static moments) about the world's planes: the centre of mass times the mass.</summary>
    public required Vector3D StaticMoments { get; init; }

    /// <summary>The principal moments of inertia, the eigenvalues of <see cref="Inertia"/>.</summary>
    public required (double I1, double I2, double I3) PrincipalMoments { get; init; }

    /// <summary>The principal axes of inertia, in the order of <see cref="PrincipalMoments"/>.</summary>
    public required (Direction3D A1, Direction3D A2, Direction3D A3) PrincipalAxes { get; init; }

    /// <summary>
    /// The most <see cref="Mass"/> may be off by its arithmetic's rounding, where that is known: a mesh's measures, which
    /// are exact for its triangles in closed form (decision 2807). It bounds the mass only, not the centre or inertia.
    /// Null for a shape's, which are integrated to their <see cref="MassOptions.Tolerance"/> instead.
    /// </summary>
    public double? EstimatedError { get; init; }

    /// <summary>The moment of inertia about <paramref name="axis"/>.</summary>
    /// <exception cref="ArgumentException">The axis is a default one.</exception>
    public double MomentOfInertia(in Axis3D axis)
    {
        Direction3D d = axis.Direction;
        if (d.X == 0 && d.Y == 0 && d.Z == 0)
        {
            throw new KernelArgumentException("The axis must be a valid axis, not a default one.", nameof(axis));
        }

        // Huygens' theorem: the inertia about the centre of mass moved to the axis's location (GProp::HOperator)
        Span<double> m = stackalloc double[9];
        Inertia.CopyTo(m);
        Vector3D r = CenterOfMass - axis.Origin;
        double rr = r.X * r.X + r.Y * r.Y + r.Z * r.Z;
        Span<double> h =
        [
            rr - r.X * r.X, -r.X * r.Y, -r.X * r.Z,
            -r.Y * r.X, rr - r.Y * r.Y, -r.Y * r.Z,
            -r.Z * r.X, -r.Z * r.Y, rr - r.Z * r.Z,
        ];
        ReadOnlySpan<double> v = [d.X, d.Y, d.Z];
        double moment = 0;
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                moment += v[i] * (m[3 * i + j] + Mass * h[3 * i + j]) * v[j];
            }
        }

        return moment;
    }

    /// <summary>The radius of gyration about <paramref name="axis"/>: the square root of the moment over the mass.</summary>
    /// <exception cref="ArgumentException">The axis is a default one.</exception>
    public double RadiusOfGyration(in Axis3D axis) => Math.Sqrt(MomentOfInertia(axis) / Mass);
}

/// <summary>How a distance between shapes is computed.</summary>
public sealed record DistanceOptions
{
    /// <summary>OCCT's defaults.</summary>
    public static DistanceOptions Default { get; } = new();

    /// <summary>Solutions within this of the minimum distance are kept as solutions too (OCCT's deflection).</summary>
    public double Deflection
    {
        get;
        init => field = value >= 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The deflection must be zero or more.");
    } = Tolerances.Linear;

    /// <summary>Compute in parallel.</summary>
    public bool Parallel { get; init; }
}

/// <summary>What a distance's closest point lies on: a vertex, inside an edge, or inside a face.</summary>
public enum ClosestFeatureKind
{
    /// <summary>A vertex.</summary>
    Vertex,

    /// <summary>The inside of an edge.</summary>
    Edge,

    /// <summary>The inside of a face.</summary>
    Face,
}

/// <summary>The minimum distance between two shapes, and where it is reached.</summary>
public sealed record DistanceResult
{
    /// <summary>The minimum distance.</summary>
    public required double Value { get; init; }

    /// <summary>Each pair of closest points (more than one where the minimum is reached in several places).</summary>
    public required ImmutableArray<DistanceSolution> Solutions { get; init; }

    /// <summary>True if a point of one shape is inside a solid of the other, itself a solid or holding one at any depth (a compound,
    /// as every part of Kerf.Modeling is): the distance is then zero.</summary>
    public bool IsInside { get; init; }

    /// <summary>
    /// How far below <see cref="Value"/> the least distance may be: the value is proved the least to within this. It is
    /// what the method that settled the distance proves (decision 2795): the deflection (at least the model's tolerance,
    /// 1e-7) where every pair near enough to matter is settled in closed form or by a search proved to that (two planes;
    /// two lines, a line and a circle, coplanar or coaxial circles; a line or circle against a plane, cylinder or sphere,
    /// a line not parallel to a plane nearest at its ends, which are measured apart; a whole sphere; two cylinders by their
    /// axes; coaxial cylinders and cones, and a cone a plane can't face; a vertex against a face; a thread's flanks, crests
    /// and roots, ruled helicoids of one screw, and the helices, edges, coaxial cylinders, cones and planes square to the
    /// axis that meet them, decision 2750), and twice the model's tolerance (2e-7) where a solid was classified against
    /// (twice its own edges' largest where the value is within that, decision 2751); up to a thousandth of the value where a pair is
    /// proved only to that share (a free-form face, a spline edge, a cone against most things, two skew circles, whose
    /// extrema OCCT iterates to, a distance reached all along a curve). A Ø5.6 pin in a Ø6 hole gives 0.2 with an
    /// allowance of 2e-7; an M8 bolt in its tapped hole, allowances of 0.2 on each, 0.0998717 with 2e-7; a spline peg in its
    /// offset hole 0.2 with up to 0.0002. Compare a
    /// clearance with it, not with zero: a value of 0.05 with an allowance of 0.00005 is a clearance of at least 0.04995.
    /// Where the search couldn't prove even a thousandth, the result carries the warning
    /// <c>measurement.distance-unproven</c>, whose <c>lower</c> is the bound it did prove.
    /// </summary>
    public double Uncertainty { get; init; }
}

/// <summary>A pair of closest points, with the sub-shapes they lie on and their parameters there.</summary>
/// <param name="PointOnA">The point on the first shape.</param>
/// <param name="PointOnB">The point on the second shape.</param>
/// <param name="FeatureKindA">What <paramref name="PointOnA"/> lies on.</param>
/// <param name="FeatureA">The vertex, edge or face of the first shape it lies on.</param>
/// <param name="ParametersA">Its parameters there: on an edge, the curve's parameter in X; on a face, (u, v); zero on a vertex.</param>
/// <param name="FeatureKindB">What <paramref name="PointOnB"/> lies on.</param>
/// <param name="FeatureB">The vertex, edge or face of the second shape it lies on.</param>
/// <param name="ParametersB">Its parameters there, as <paramref name="ParametersA"/>.</param>
public readonly record struct DistanceSolution(Point3D PointOnA, Point3D PointOnB, ClosestFeatureKind FeatureKindA, Shape FeatureA, Point2D ParametersA,
                                               ClosestFeatureKind FeatureKindB, Shape FeatureB, Point2D ParametersB);

/// <summary>Where a line meets a face of a shape.</summary>
/// <param name="Point">The point.</param>
/// <param name="LineParameter">The point's parameter on the line: its signed distance from the line's location.</param>
/// <param name="Face">The face.</param>
/// <param name="U">The point's u on the face's surface.</param>
/// <param name="V">The point's v on the face's surface.</param>
/// <param name="Containment">Inside the face, or on its boundary.</param>
public readonly record struct LineHit(Point3D Point, double LineParameter, Face Face, double U, double V, Containment Containment);
