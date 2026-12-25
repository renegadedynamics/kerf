// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: how far a face's mesh is from its surface, bounded on the triangles themselves, whatever algorithm made them
/// (decisions 2860 and 2868). OCCT's control measures the surface's distance from each triangle's plane at the triangle's
/// middle in parameters and its links' midpoints, which isn't the mesh's distance from the surface: a B-spline extrusion
/// meshed at 0.001 was 0.0107 from its surface, and the control's own figure, 0.0133, was never reported.
/// </summary>
/// <remarks>
/// <para>
/// <b>In closed form.</b> A plane's triangle is as far from it as its furthest corner. A sphere bounds a ball, so a
/// triangle's furthest point inside it is R less the least distance from the centre to the triangle, and outside it the
/// furthest corner; a cylinder likewise, with the least distance from the axis to the triangle, measured across it (the
/// triangle seen along the axis). Both are exact. A cone bounds a convex solid on one nappe, and a point's signed distance
/// from it, f (positive inside), is concave, so over a triangle f is at most its tangent plane's largest at a corner, taken at
/// the furthest inside of the samples below, and at least its least at a corner: a bound.
/// </para>
/// <para>
/// <b>Elsewhere, a torus among them,</b> the triangle T is divided n by n, and each point q of the grid compared with the
/// surface at the same share of the corners' parameters, φ: d = |q − S(φ)|, the distance to a point of the surface, so never
/// less than q's distance from it. Over each small triangle, T less S at the parameters interpolated is at most the largest
/// d at its corners plus the linear interpolation's error, (|S_uu| Δu² + 2 |S_uv| Δu Δv + |S_vv| Δv²) / 8 over the
/// small triangle's spans Δu and Δv in the parameters: so no point of T is further from the surface than that. The second
/// derivatives are bounded in closed form on a torus (R + r, r and r), and from the poles on a B-spline or a Bézier, or an
/// extrusion or a revolution of a line or of one (<see cref="PoleBounds"/>, decision 2869). On another surface, an offset
/// among them, each is the largest at the triangle's corners and middle, doubled: that bound holds wherever a second
/// derivative over a triangle is within twice the largest sampled, which isn't proven, and the face's measure says so. A
/// triangle whose bound passes the limit is divided again at 8 and 16, each point now projected to its foot on the surface
/// (Gauss-Newton, every step on the surface, the nearest kept) and the parameters interpolated from the feet, until it's
/// decided.
/// </para>
/// <para>
/// A face's bound is the largest of its triangles'. The furthest point said beside it is one footed: its offset from the
/// surface square to it there, so its distance from the surface near it (decision 2869). A point whose foot wasn't found
/// is kept apart, as only at most its distance from a point of the surface.
/// </para>
/// </remarks>
internal static class MeshDeviation
{
    // The weights of the seven samples at which a cone's signed distance is compared for its tangent plane
    private static readonly (double A, double B, double C)[] Samples =
    [
        (1.0 / 3, 1.0 / 3, 1.0 / 3),
        (0.5, 0.25, 0.25), (0.25, 0.5, 0.25), (0.25, 0.25, 0.5),
        (0.5, 0.5, 0.0), (0.0, 0.5, 0.5), (0.5, 0.0, 0.5),
    ];

    // How near two corners of a triangle are taken as one point
    private const double Coincident = 1e-9;

    // The divisions of a triangle tried in turn: the first with no projection, the second with two steps, the others to the
    // foot
    private static readonly int[] Divisions = [2, 4, 8, 16];

    /// <summary>
    /// The mesh's measure against the surface: the furthest its triangles can be from it, as above, and the furthest of
    /// their points footed on it, in the surface's coordinates (the nodes' before they're stored in the face).
    /// </summary>
    public static MeshMeasure Of(FaceSurfaceAdaptor surface, Triangulation triangulation, double limit) => Of(surface, triangulation, limit, new Checker(surface), out _);

    /// <summary>What a measure found of a mesh's triangles, for the measure of the mesh split from it.</summary>
    internal sealed class Findings
    {
        /// <summary>The triangles, by their numbers from 1, that weren't found within the limit; every other was.</summary>
        public List<int> Suspects { get; } = [];

        /// <summary>Those of them that weren't found within the coarser deflection the mesh was made to either.</summary>
        public List<int> Past { get; } = [];

        /// <summary>The furthest bound and the furthest point footed of the triangles found within the limit.</summary>
        public double Bound { get; internal set; }

        /// <inheritdoc cref="Bound"/>
        public double Footed { get; internal set; }

        /// <summary>Whether every bound was proven.</summary>
        public bool Proven { get; internal set; } = true;

        /// <summary>Whether the measure stopped before the last triangle.</summary>
        public bool Stopped { get; internal set; }

        /// <summary>The mesh measured.</summary>
        public required Triangulation Mesh { get; init; }
    }

    /// <summary>
    /// <see cref="Of(FaceSurfaceAdaptor, Triangulation, double)"/>, with what was found of the triangles. The surface's bounds are
    /// <paramref name="checker"/>'s, made once for a face however often it's measured. Where the mesh is one split from another
    /// (<see cref="MeshRefinement"/>: a triangle not split keeps its number), <paramref name="before"/> is what was found of
    /// that one, and only the triangles that are new or weren't found within the limit are measured. With
    /// <paramref name="untilOver"/> the measure stops at the first of the finer divisions with a point past the limit: the
    /// mesh strays, by at least the figures given. Where the mesh was made only to a coarser deflection, <paramref name="made"/>,
    /// and strays, its triangles past the first <see cref="Furthest"/> are bounded only as far as that asks.
    /// </summary>
    public static MeshMeasure Of(FaceSurfaceAdaptor surface, Triangulation triangulation, double limit, Checker checker, out Findings found, Findings? before = null, bool untilOver = false, double made = 0.0)
    {
        found = new Findings { Mesh = triangulation };
        List<int> suspects = found.Suspects;
        HashSet<int>? again = before is null ? null : [.. before.Suspects];
        if (before is not null)
        {
            (found.Bound, found.Footed, found.Proven) = (before.Bound, before.Footed, before.Proven);
        }

        var figures = new Figures
        {
            Bound = found.Bound, Footed = found.Footed, Proven = found.Proven, Candidates = [], Budget = PointsEach * (long)triangulation.TriangleCount,
        };
        if (triangulation.TriangleCount == 0 || !triangulation.HasUVNodes)
        {
            return new MeshMeasure(0.0, limit, 0.0, 0.0, true, FootKind.Exact);
        }

        (Bound bound, Curvatures? torus, Torus3D? feet, PoleBounds? poles) = checker.Means;
        Curvatures[]? nodeCurvature = null;
        List<(int T, double First, Curvatures Curvature, bool Tight)>? pending = null;

        Span<Point3D> corners = stackalloc Point3D[3];
        Span<Point2D> parameters = stackalloc Point2D[3];
        Span<int> nodes = stackalloc int[3];
        for (int t = 1; t <= triangulation.TriangleCount; t++)
        {
            triangulation.Triangle(t).Get(out nodes[0], out nodes[1], out nodes[2]);
            if (before is not null && t <= before.Mesh.TriangleCount && !again!.Contains(t))
            {
                before.Mesh.Triangle(t).Get(out int a, out int b, out int c);
                if (a == nodes[0] && b == nodes[1] && c == nodes[2])
                {
                    continue;
                }
            }

            for (int k = 0; k < 3; k++)
            {
                corners[k] = triangulation.Node(nodes[k]);
                parameters[k] = triangulation.UVNode(nodes[k]);
            }

            // A triangle with two corners at one point, as at a cone's apex, has no area, and its points are those of its
            // other two sides, each a neighbour's side too: its corners' parameters, at a pole, can't be interpolated
            if (corners[0].DistanceSquaredTo(corners[1]) <= Coincident * Coincident || corners[1].DistanceSquaredTo(corners[2]) <= Coincident * Coincident
                || corners[2].DistanceSquaredTo(corners[0]) <= Coincident * Coincident)
            {
                continue;
            }

            if (bound.Kind != BoundKind.None && bound.Of(corners, out double distance) is double exact)
            {
                figures.Bound = Math.Max(figures.Bound, exact);
                figures.Footed = Math.Max(figures.Footed, distance);
                if (exact > limit)
                {
                    suspects.Add(t);
                    if (exact > made)
                    {
                        found.Past.Add(t);
                    }
                }
                else
                {
                    (found.Bound, found.Footed) = (Math.Max(found.Bound, exact), Math.Max(found.Footed, distance));
                }

                continue;
            }

            Curvatures curvature;
            if (torus is { } closedForm)
            {
                curvature = closedForm;
            }
            else if (poles is not null && FromPoles(poles, parameters, whole: true) is { } proved)
            {
                // The whole patches' bounds first; the triangle's own box's where they don't decide it (Divided)
                curvature = proved;
            }
            else
            {
                // Sampled, so the face's bound isn't proven
                figures.Proven = false;
                nodeCurvature ??= new Curvatures[triangulation.NodeCount + 1];
                var middle = new Point2D((parameters[0].X + parameters[1].X + parameters[2].X) / 3, (parameters[0].Y + parameters[1].Y + parameters[2].Y) / 3);
                curvature = Curvature(surface, middle);
                for (int k = 0; k < 3; k++)
                {
                    if (!nodeCurvature[nodes[k]].Known)
                    {
                        nodeCurvature[nodes[k]] = Curvature(surface, parameters[k]);
                    }

                    curvature = curvature.Max(nodeCurvature[nodes[k]]);
                }

                curvature = curvature.Doubled();
            }

            // First 2 by 2 with the points' own parameters, which decides most triangles cheaply
            bool tight = poles is null;
            double footed = figures.Footed;
            figures.Footed = 0.0;
            double first = Subdivided(surface, feet, poles, corners, parameters, Math.Max(limit, made), ref curvature, ref tight, 0, 0, ref figures);
            if (first <= limit)
            {
                figures.Bound = Math.Max(figures.Bound, first);
                (found.Bound, found.Footed) = (Math.Max(found.Bound, first), Math.Max(found.Footed, figures.Footed));
            }
            else
            {
                (pending ??= []).Add((t, first, curvature, tight));
            }

            figures.Footed = Math.Max(figures.Footed, footed);
        }

        // The rest, furthest first: the face's bound rises soonest to what it will be, and a triangle is divided no further
        // once it's within it, as it can't raise it
        if (pending is not null)
        {
            pending.Sort(static (a, b) => b.First.CompareTo(a.First));
            int done = 0;
            foreach ((int t, double first, Curvatures kept, bool wasTight) in pending)
            {
                double asked = made > limit && done++ >= Furthest && figures.Footed > limit ? made : limit;
                if (untilOver && figures.Footed > limit)
                {
                    suspects.Add(t);
                    found.Stopped = true;
                    continue;
                }

                triangulation.Triangle(t).Get(out nodes[0], out nodes[1], out nodes[2]);
                for (int k = 0; k < 3; k++)
                {
                    corners[k] = triangulation.Node(nodes[k]);
                    parameters[k] = triangulation.UVNode(nodes[k]);
                }

                Curvatures curvature = kept;
                bool tight = wasTight;
                (double footed, double unfooted) = (figures.Footed, figures.Unfooted);
                (figures.Footed, figures.Unfooted) = (0.0, 0.0);
                double rest = first <= Math.Max(figures.Bound, asked) ? first
                    : Subdivided(surface, feet, poles, corners, parameters, asked, ref curvature, ref tight, 1, Divisions.Length - 1, ref figures);
                double least = Math.Min(first, rest);
                figures.Bound = Math.Max(figures.Bound, least);
                if (least > limit || figures.Unfooted > limit)
                {
                    suspects.Add(t);
                    if (least > made || figures.Unfooted > made)
                    {
                        found.Past.Add(t);
                    }
                }
                else
                {
                    (found.Bound, found.Footed) = (Math.Max(found.Bound, least), Math.Max(found.Footed, figures.Footed));
                }

                (figures.Footed, figures.Unfooted) = (Math.Max(figures.Footed, footed), Math.Max(figures.Unfooted, unfooted));
            }

            suspects.Sort();
            found.Past.Sort();
        }

        // A closed form's distances are the surface's own. A foot found by Newton's method is only nearest about it, so where
        // the poles bound the surface the furthest points footed are each searched for their nearest over all of it, and
        // the furthest proven is said as at least that far; elsewhere they're said as footed only
        FootKind feetKind = bound.Kind != BoundKind.None || torus is not null ? FootKind.Exact : FootKind.Local;
        // (only those past the limit, as only they can make the face's "is further")
        if (feetKind == FootKind.Local && poles is not null && figures.Bound > limit && figures.Footed > limit)
        {
            feetKind = FootKind.AtLeast;
            double proven = 0.0;
            figures.Candidates.Sort(static (a, b) => b.Distance.CompareTo(a.Distance));
            foreach ((double footed, Point3D point) in figures.Candidates)
            {
                if (footed <= proven || footed <= limit)
                {
                    break;
                }

                proven = Math.Max(proven, poles.Nearest(surface, point, footed));
            }

            figures.Footed = proven;
        }

        found.Proven = figures.Proven;
        return new MeshMeasure(figures.Bound, limit, figures.Footed, figures.Unfooted, figures.Proven, feetKind);
    }

    // What a surface's triangles are measured with: its closed form, or its second derivatives' bounds on a torus, in closed
    // form (|S_uu| ≤ R + r, |S_vv| = r, |S_uv| ≤ r); on a B-spline, a Bézier, or an extrusion or revolution of one, from the
    // poles (decision 2869); elsewhere sampled, each node's once
    private static (Bound Bound, Curvatures? Torus, Torus3D? Feet, PoleBounds? Poles) MeansOf(FaceSurfaceAdaptor surface)
    {
        SurfaceKind kind = surface.GetType();
        Bound bound = kind switch
        {
            SurfaceKind.Plane => Bound.Plane(surface.Plane()),
            SurfaceKind.Cylinder => Bound.Cylinder(surface.Cylinder()),
            SurfaceKind.Sphere => Bound.Sphere(surface.Sphere()),
            SurfaceKind.Cone => Bound.Cone(surface.Cone()),
            _ => default,
        };
        Curvatures? torus = kind == SurfaceKind.Torus
            ? new Curvatures(surface.Torus().MajorRadius + surface.Torus().MinorRadius, surface.Torus().MinorRadius, surface.Torus().MinorRadius)
            : null;
        Torus3D? feet = kind == SurfaceKind.Torus ? surface.Torus() : null;
        PoleBounds? poles = kind is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface or SurfaceKind.SurfaceOfExtrusion or SurfaceKind.SurfaceOfRevolution
            ? PoleBounds.Of(surface.Face())
            : null;
        return (bound, torus, feet, poles);
    }

    /// <summary>
    /// Kerf (decision 84402): one triangle at a time measured as <see cref="Of(FaceSurfaceAdaptor, Triangulation, double)"/> measures a mesh's, for
    /// <see cref="MeshRefinement"/>, which splits those that aren't within a limit.
    /// </summary>
    internal sealed class Checker
    {
        private readonly FaceSurfaceAdaptor _surface;
        private readonly Bound _bound;
        private readonly Curvatures? _torus;
        private readonly Torus3D? _feet;
        private readonly PoleBounds? _poles;

        public Checker(FaceSurfaceAdaptor surface)
        {
            _surface = surface;
            (_bound, _torus, _feet, _poles) = MeansOf(surface);
        }

        /// <summary>Whether a triangle's distance is worked out from its corners alone.</summary>
        public bool IsClosedForm => _bound.Kind != BoundKind.None;

        /// <summary>What the surface's triangles are measured with.</summary>
        public (Bound Bound, Curvatures? Torus, Torus3D? Feet, PoleBounds? Poles) Means => (_bound, _torus, _feet, _poles);

        /// <summary>
        /// Whether a point of the triangle, divided at most 8 by 8, is further than the limit from the surface, or is near
        /// enough to it (a tenth) that its bound past the limit may be so. A triangle only the bound can't confirm, its points
        /// well within, isn't said to stray: on a surface whose derivatives run high on a short span no split would settle it.
        /// </summary>
        public bool Strays(ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters, double limit)
        {
            if (corners[0].DistanceSquaredTo(corners[1]) <= Coincident * Coincident || corners[1].DistanceSquaredTo(corners[2]) <= Coincident * Coincident
                || corners[2].DistanceSquaredTo(corners[0]) <= Coincident * Coincident)
            {
                return false;
            }

            if (_bound.Kind != BoundKind.None && _bound.Of(corners, out double distance) is double exact)
            {
                return exact > limit && distance > Near * limit;
            }

            Curvatures curvature;
            if (_torus is { } closedForm)
            {
                curvature = closedForm;
            }
            else if (_poles is not null && FromPoles(_poles, parameters, whole: true) is { } proved)
            {
                curvature = proved;
            }
            else
            {
                var middle = new Point2D((parameters[0].X + parameters[1].X + parameters[2].X) / 3, (parameters[0].Y + parameters[1].Y + parameters[2].Y) / 3);
                curvature = Curvature(_surface, middle);
                for (int k = 0; k < 3; k++)
                {
                    curvature = curvature.Max(Curvature(_surface, parameters[k]));
                }

                curvature = curvature.Doubled();
            }

            double furthest = 0.0;
            bool tight = _poles is null;
            for (int division = 0; division < Divisions.Length - 1; division++)
            {
                var figures = new Figures { Proven = true, Budget = long.MaxValue };
                if (Subdivided(_surface, _feet, _poles, corners, parameters, limit, ref curvature, ref tight, division, division, ref figures) <= limit)
                {
                    return false;
                }

                // A point of it is further than the limit: no finer division brings its bound within
                furthest = Math.Max(furthest, figures.Footed);
                if (furthest > limit)
                {
                    return true;
                }
            }

            return furthest > Near * limit;
        }

        private const double Near = 0.9;

        /// <summary>The furthest of a link's three inner quarter points from the surface near it.</summary>
        public double LinkDeviation(in Point3D p, in Point2D at, in Point3D q, in Point2D to)
        {
            double furthest = 0.0;
            for (int k = 1; k <= 3; k++)
            {
                double w = k / 4.0;
                var point = new Point3D(p.X + w * (q.X - p.X), p.Y + w * (q.Y - p.Y), p.Z + w * (q.Z - p.Z));
                furthest = Math.Max(furthest, Distance(point, new Point2D(at.X + w * (to.X - at.X), at.Y + w * (to.Y - at.Y))));
            }

            return furthest;
        }

        /// <summary>The point's distance from its foot on the surface near the parameters, or at most from the point there.</summary>
        public double Distance(in Point3D point, in Point2D near)
        {
            double u = near.X, v = near.Y;
            return _feet is { } torus ? TorusFoot(torus, point, ref u, ref v, out _)
                : Projected(_surface, point, ref u, ref v, point.DistanceTo(_surface.Value(u, v)), 16, out _);
        }
    }

    // The face's figures so far
    private struct Figures
    {
        public double Bound;
        public double Footed;
        public double Unfooted;
        public bool Proven;

        // The points the finer divisions may still take, and have taken
        public long Budget;
        public long Spent;

        // The furthest points footed, at most Kept of them, for the search for their nearest
        public List<(double Distance, Point3D Point)> Candidates;

        public void Footing(double distance, in Point3D point)
        {
            Footed = Math.Max(Footed, distance);
            Candidates ??= [];
            if (Candidates.Count < Kept)
            {
                Candidates.Add((distance, point));
                return;
            }

            int least = 0;
            for (int i = 1; i < Candidates.Count; i++)
            {
                least = Candidates[i].Distance < Candidates[least].Distance ? i : least;
            }

            if (distance > Candidates[least].Distance)
            {
                Candidates[least] = (distance, point);
            }
        }
    }

    // The points a face's finer divisions may take, for each of its triangles: a few times the 4 by 4 grid's
    private const int PointsEach = 64;

    // How many triangles, by their first bounds the furthest, of a mesh made to a coarser deflection than it is measured against
    // are measured as closely as those of one that isn't
    private const int Furthest = 64;

    // How many of a face's furthest points footed are searched for their nearest
    private const int Kept = 4;

    // How far past the poles' knots a triangle's own parameters may lie and still be taken as on them: the mesher's nodes can
    // be a confusion outside, where the end span's polynomial differs from its values on the span by nothing to speak of
    private const double KnotSlack = 1e-9;

    // The triangle's bounds from the poles, over its box of parameters, widened by itself each way where asked (for its
    // points' feet) and cut to the knots; null where its own box is off the knots
    private static Curvatures? FromPoles(PoleBounds poles, ReadOnlySpan<Point2D> parameters, bool widen = true, bool whole = false)
    {
        double u0 = Math.Min(parameters[0].X, Math.Min(parameters[1].X, parameters[2].X));
        double u1 = Math.Max(parameters[0].X, Math.Max(parameters[1].X, parameters[2].X));
        double v0 = Math.Min(parameters[0].Y, Math.Min(parameters[1].Y, parameters[2].Y));
        double v1 = Math.Max(parameters[0].Y, Math.Max(parameters[1].Y, parameters[2].Y));
        (double uLo, double uHi, double vLo, double vHi) = poles.Domain;
        double su = KnotSlack * Math.Max(1.0, Math.Abs(u0) + Math.Abs(u1)), sv = KnotSlack * Math.Max(1.0, Math.Abs(v0) + Math.Abs(v1));
        if (u0 < uLo - su || u1 > uHi + su || v0 < vLo - sv || v1 > vHi + sv)
        {
            return null;
        }

        double wu = widen ? u1 - u0 : 0.0, wv = widen ? v1 - v0 : 0.0;
        double lu = Math.Max(Math.Min(uLo, u0), u0 - wu), hu = Math.Min(Math.Max(uHi, u1), u1 + wu);
        double lv = Math.Max(Math.Min(vLo, v0), v0 - wv), hv = Math.Min(Math.Max(vHi, v1), v1 + wv);
        PoleBounds.Sizes sizes = poles.Over(lu, hu, lv, hv, whole);
        return double.IsFinite(sizes.UU + sizes.VV + sizes.UV)
            ? new Curvatures(sizes.UU, sizes.VV, sizes.UV) with { Lo = lu, Hi = hu, VLo = lv, VHi = hv }
            : null;
    }

    // The sizes of the surface's second derivatives, |S_uu|, |S_vv| and |S_uv|, bounds of them over a triangle
    internal readonly record struct Curvatures(double UU, double VV, double UV)
    {
        // The box of parameters the bound holds over, where it's the poles' (infinite otherwise): a small triangle whose
        // points' feet fall outside it is bounded from its points' own parameters only
        public double Lo { get; init; } = double.NegativeInfinity;

        public double Hi { get; init; } = double.PositiveInfinity;

        public double VLo { get; init; } = double.NegativeInfinity;

        public double VHi { get; init; } = double.PositiveInfinity;

        public bool Known => UU > 0 || VV > 0 || UV > 0 || double.IsPositiveInfinity(UU);

        public Curvatures Max(Curvatures other) => new(Math.Max(UU, other.UU), Math.Max(VV, other.VV), Math.Max(UV, other.UV));

        public Curvatures Doubled() => new(2 * UU, 2 * VV, 2 * UV);

        // The linear interpolation's error over a small triangle whose corners span du and dv in the parameters: at a point,
        // half of Σ μ D²S[δ, δ] over its corners' offsets δ. The weighted squares of the offsets in u are at most a quarter
        // of du² (a variance over an interval), likewise in v, and Σ μ |δu δv| is at most the root of their product
        // (Cauchy-Schwarz), so it's at most (UU du² + 2 UV du dv + VV dv²) / 8: a long thin triangle along u gains nothing
        // from S_uv
        public double Error(double du, double dv) => (UU * du * du + 2 * UV * du * dv + VV * dv * dv) / 8;
    }

    // The second derivatives' sizes at (u, v); infinite where they can't be evaluated, so the triangle is divided to the end
    // and its bound said
    private static Curvatures Curvature(FaceSurfaceAdaptor surface, Point2D at)
    {
        try
        {
            surface.D2(at.X, at.Y, out _, out _, out _, out Vector3D uu, out Vector3D vv, out Vector3D uv);
            var sizes = new Curvatures(uu.Magnitude, vv.Magnitude, uv.Magnitude);
            // A zero everywhere (a plane's) is known too
            return double.IsFinite(sizes.UU + sizes.VV + sizes.UV) ? sizes with { UU = Math.Max(sizes.UU, double.Epsilon) }
                                                                   : new Curvatures(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return new Curvatures(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        }
    }

    // The triangle divided n by n, for n of Divisions from the from-th to the to-th in turn, until its bound is within the
    // limit or the face's bound so far: the least bound, the furthest point footed and the furthest whose foot wasn't found
    // taken into the figures; the bounds on the derivatives as tightened kept in curvature
    private static double Subdivided(FaceSurfaceAdaptor surface, Torus3D? feet, PoleBounds? poles, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters, double limit,
                                     ref Curvatures curvature, ref bool tight, int from, int to, ref Figures figures)
    {
        double bound = double.PositiveInfinity, largest = 0.0, unfooted = 0.0;
        Point3D largestAt = default;
        bool finest = false;
        double best = double.PositiveInfinity;
        for (int d = from; d <= to; d++)
        {
            int n = Divisions[d];
            // First 2 by 2 with the points' own parameters, which decides most triangles cheaply; then 4 by 4 with a step or
            // two of Newton's method from each point's parameters, which takes out most of a point's figure that is its
            // distance along the surface; then, where that doesn't decide, finer and to the foot
            int steps = d == 0 ? 0 : d == 1 ? 2 : 16;
            bound = Divided(surface, feet, poles, corners, parameters, n, steps, limit, Math.Max(limit, figures.Bound), d <= 1 ? 0.5 * limit : 0.0, ref curvature, ref tight,
                            own: d == Divisions.Length - 1, ref figures.Spent, figures.Budget, out largest, out largestAt, out unfooted);
            finest = d == Divisions.Length - 1;
            // Within the limit, it's decided, and within the face's bound so far it can't raise it. Past both, it's divided
            // to the finest, so the bound said is as near the furthest point as the division can bring it. Each division's
            // bound holds, so the least is taken
            best = Math.Min(best, bound);
            if (best <= Math.Max(limit, figures.Bound))
            {
                break;
            }

            // A face whose triangles can't be decided within the limit (a rational surface whose weights differ widely, as a
            // dome's middle weighted 30) would otherwise divide every triangle to the finest to bring its bound near the
            // face's: past a budget of points, a triangle is divided no further, and its bound, which holds, is taken
            figures.Spent += (Divisions[d] + 1) * (Divisions[d] + 2) / 2;
            if (figures.Spent > figures.Budget)
            {
                break;
            }
        }

        // The furthest point footed is kept; one whose foot wasn't found only at the finest, where Newton's method has had
        // its full steps (at the first, two steps leave most points short of their feet)
        if (largest > 0)
        {
            figures.Footing(largest, largestAt);
        }

        if (finest)
        {
            figures.Unfooted = Math.Max(figures.Unfooted, unfooted);
        }

        return best;
    }

    // The bound over the triangle divided n by n: at each small triangle the largest of its corners' distances to the surface
    // at their parameters, plus the interpolation's error there; the largest distance of a point from its foot, and the
    // largest of a point projected whose foot wasn't found (a distance to a point of the surface, so only at most its own)
    private static double Divided(FaceSurfaceAdaptor surface, Torus3D? feet, PoleBounds? poles, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters,
                                  int n, int steps, double limit, double enough, double near, ref Curvatures curvature, ref bool tight, bool own,
                                  ref long spent, long budget, out double largest, out Point3D largestAt, out double unfooted)
    {
        int count = (n + 1) * (n + 2) / 2;
        // Each point's distance at its share of the corners' parameters, and from its foot found by projection: a small
        // triangle's bound holds with either set of parameters interpolated, and the smaller is taken (a foot found across a
        // seam, or anywhere about a pole, spans the parameters widely, where the shares don't)
        Span<double> distance = count <= 160 ? stackalloc double[count] : new double[count];
        Span<Point2D> at = count <= 160 ? stackalloc Point2D[count] : new Point2D[count];
        Span<double> footDistance = count <= 160 ? stackalloc double[count] : new double[count];
        Span<Point2D> foot = count <= 160 ? stackalloc Point2D[count] : new Point2D[count];
        largest = 0.0;
        largestAt = default;
        unfooted = 0.0;
        for (int a = 0; a <= n; a++)
        {
            for (int b = 0; a + b <= n; b++)
            {
                int c = n - a - b;
                double wa = (double)a / n, wb = (double)b / n, wc = (double)c / n;
                var q = new Point3D(wa * corners[0].X + wb * corners[1].X + wc * corners[2].X,
                                    wa * corners[0].Y + wb * corners[1].Y + wc * corners[2].Y,
                                    wa * corners[0].Z + wb * corners[1].Z + wc * corners[2].Z);
                double u = wa * parameters[0].X + wb * parameters[1].X + wc * parameters[2].X;
                double v = wa * parameters[0].Y + wb * parameters[1].Y + wc * parameters[2].Y;
                double d = q.DistanceTo(surface.Value(u, v));
                int i = Index(a, b, n);
                distance[i] = d;
                at[i] = new Point2D(u, v);
                double fu = u, fv = v;
                // On a torus the foot is found in closed form, at once; elsewhere only where the points' own parameters
                // don't decide the triangle, below
                footDistance[i] = feet is { } torus ? TorusFoot(torus, q, ref fu, ref fv, out _) : d;
                foot[i] = new Point2D(fu, fv);
                if (feet is not null && footDistance[i] > largest)
                {
                    (largest, largestAt) = (footDistance[i], q);
                }
            }
        }

        if (feet is null)
        {
            // Within the limit by the points' own parameters, it's decided without a foot
            double plain = Bounded(distance, at, distance, at, n, curvature, null, limit, feetToo: false);
            // Past the limit with the whole patches' bounds, the triangle's own box's (widened for its feet) are taken,
            // before any foot is looked for; and a triangle within the face's bound so far needs none, as it can't raise it
            if (plain > enough && !tight)
            {
                tight = true;
                if (FromPoles(poles!, parameters) is { } boxed)
                {
                    curvature = boxed;
                    plain = Bounded(distance, at, distance, at, n, curvature, null, limit, feetToo: false);
                }
            }

            // At the first division, 2 by 2, no foot is looked for: it's only the cheap first try
            if (plain <= enough || steps == 0)
            {
                return plain;
            }

            // Otherwise each point past half the limit (at the first division; every point at the finer) is footed: one
            // within it decides nothing past it, and isn't said
            for (int a = 0; a <= n; a++)
            {
                for (int b = 0; a + b <= n; b++)
                {
                    int i = Index(a, b, n), c = n - a - b;
                    if (!(distance[i] > near))
                    {
                        continue;
                    }

                    double wa = (double)a / n, wb = (double)b / n, wc = (double)c / n;
                    var q = new Point3D(wa * corners[0].X + wb * corners[1].X + wc * corners[2].X,
                                        wa * corners[0].Y + wb * corners[1].Y + wc * corners[2].Y,
                                        wa * corners[0].Z + wb * corners[1].Z + wc * corners[2].Z);
                    double fu = at[i].X, fv = at[i].Y;
                    footDistance[i] = Projected(surface, q, ref fu, ref fv, distance[i], steps, out bool footed);
                    foot[i] = new Point2D(fu, fv);
                    if (footed)
                    {
                        if (footDistance[i] > largest)
                        {
                            (largest, largestAt) = (footDistance[i], q);
                        }
                    }
                    else
                    {
                        unfooted = Math.Max(unfooted, footDistance[i]);
                    }
                }
            }
        }

        if (!own)
        {
            return Bounded(distance, at, footDistance, foot, n, curvature, null, limit, feetToo: true);
        }

        // At the finest division each small triangle's own box is bounded from the poles, where it's small, and a small
        // triangle still past the limit is halved again where it's past, down to Deeper levels more, within the face's
        // budget of points: a short knot span whose second derivative runs high is then bounded over a sliver of it
        double bound = 0.0;
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; a + b < n; b++)
            {
                int i = Index(a, b, n), j = Index(a + 1, b, n), k = Index(a, b + 1, n);
                double up = Smallest(distance, at, footDistance, foot, i, j, k, curvature, poles, limit, feetToo: true);
                if (up > enough && Undecided(footDistance, i, j, k, limit))
                {
                    up = Math.Min(up, Refined(surface, feet, poles, corners, parameters, curvature, limit, enough, Deeper, ref spent, budget,
                                              Grid(distance, at, footDistance, foot, a, b, n, i), Grid(distance, at, footDistance, foot, a + 1, b, n, j), Grid(distance, at, footDistance, foot, a, b + 1, n, k), ref largest, ref largestAt, ref unfooted));
                }

                bound = Math.Max(bound, up);
                if (a + b + 1 < n)
                {
                    int l = Index(a + 1, b + 1, n);
                    double down = Smallest(distance, at, footDistance, foot, j, k, l, curvature, poles, limit, feetToo: true);
                    if (down > enough && Undecided(footDistance, j, k, l, limit))
                    {
                        down = Math.Min(down, Refined(surface, feet, poles, corners, parameters, curvature, limit, enough, Deeper, ref spent, budget,
                                                      Grid(distance, at, footDistance, foot, a + 1, b, n, j), Grid(distance, at, footDistance, foot, a, b + 1, n, k), Grid(distance, at, footDistance, foot, a + 1, b + 1, n, l), ref largest, ref largestAt, ref unfooted));
                    }

                    bound = Math.Max(bound, down);
                }
            }
        }

        return bound;
    }

    // Grid point (a, b) of a triangle divided n by n as a sample: its shares of the corners and its figures
    private static Sample Grid(ReadOnlySpan<double> distance, ReadOnlySpan<Point2D> at, ReadOnlySpan<double> footDistance, ReadOnlySpan<Point2D> foot,
                               int a, int b, int n, int index) =>
        new((double)a / n, (double)b / n, distance[index], at[index], footDistance[index], foot[index]);

    // How many levels more a small triangle past the limit at the finest division is halved
    private const int Deeper = 3;

    // Whether halving a small triangle can decide it: not where a corner is already past the limit, so the triangle is,
    // and halving would only bring its bound nearer, at many points' cost
    private static bool Undecided(ReadOnlySpan<double> footDistance, int i, int j, int k, double limit) =>
        footDistance[i] <= limit && footDistance[j] <= limit && footDistance[k] <= limit;

    // A point of a triangle: its shares of the corners, its distance to the surface at its parameters, and from its foot
    private readonly record struct Sample(double A, double B, double Distance, Point2D At, double FootDistance, Point2D Foot);

    // A small triangle halved into four, each bounded as a small triangle is and halved again while it's past the limit and
    // the face's bound so far, its corners aren't, and levels and the budget remain: the largest of the four's bounds
    private static double Refined(FaceSurfaceAdaptor surface, Torus3D? feet, PoleBounds? poles, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters,
                                  Curvatures curvature, double limit, double enough, int levels, ref long spent, long budget, Sample p, Sample q, Sample r,
                                  ref double largest, ref Point3D largestAt, ref double unfooted)
    {
        if (levels == 0 || spent > budget)
        {
            return double.PositiveInfinity;
        }

        spent += 3;
        Sample pq = Halfway(surface, feet, corners, parameters, p, q, ref largest, ref largestAt, ref unfooted);
        Sample qr = Halfway(surface, feet, corners, parameters, q, r, ref largest, ref largestAt, ref unfooted);
        Sample rp = Halfway(surface, feet, corners, parameters, r, p, ref largest, ref largestAt, ref unfooted);
        double bound = 0.0;
        Span<Sample> four = [p, pq, rp, pq, q, qr, rp, qr, r, pq, qr, rp];
        for (int c = 0; c < 4; c++)
        {
            Sample a = four[3 * c], b = four[3 * c + 1], d = four[3 * c + 2];
            double child = Three(a, b, d, curvature, poles, limit);
            if (child > enough && a.FootDistance <= limit && b.FootDistance <= limit && d.FootDistance <= limit)
            {
                child = Math.Min(child, Refined(surface, feet, poles, corners, parameters, curvature, limit, enough, levels - 1, ref spent, budget, a, b, d,
                                                ref largest, ref largestAt, ref unfooted));
            }

            bound = Math.Max(bound, child);
        }

        return bound;
    }

    // Three samples' small triangle's bound, as Smallest
    private static double Three(Sample a, Sample b, Sample c, Curvatures curvature, PoleBounds? poles, double limit)
    {
        Span<double> distance = [a.Distance, b.Distance, c.Distance];
        Span<Point2D> at = [a.At, b.At, c.At];
        Span<double> footDistance = [a.FootDistance, b.FootDistance, c.FootDistance];
        Span<Point2D> foot = [a.Foot, b.Foot, c.Foot];
        return Smallest(distance, at, footDistance, foot, 0, 1, 2, curvature, poles, limit, feetToo: true);
    }

    // The point halfway between two samples, measured as a grid point at the finest division is: at its parameters, and
    // from its foot
    private static Sample Halfway(FaceSurfaceAdaptor surface, Torus3D? feet, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters, Sample p, Sample q,
                                  ref double largest, ref Point3D largestAt, ref double unfooted)
    {
        double wa = 0.5 * (p.A + q.A), wb = 0.5 * (p.B + q.B), wc = 1 - wa - wb;
        var point = new Point3D(wa * corners[0].X + wb * corners[1].X + wc * corners[2].X,
                                wa * corners[0].Y + wb * corners[1].Y + wc * corners[2].Y,
                                wa * corners[0].Z + wb * corners[1].Z + wc * corners[2].Z);
        double u = wa * parameters[0].X + wb * parameters[1].X + wc * parameters[2].X;
        double v = wa * parameters[0].Y + wb * parameters[1].Y + wc * parameters[2].Y;
        double d = point.DistanceTo(surface.Value(u, v));
        double fu = u, fv = v;
        bool footed;
        double footDistance = feet is { } torus ? TorusFoot(torus, point, ref fu, ref fv, out footed) : Projected(surface, point, ref fu, ref fv, d, 16, out footed);
        if (footed && footDistance > largest)
        {
            (largest, largestAt) = (footDistance, point);
        }
        else if (!footed)
        {
            unfooted = Math.Max(unfooted, footDistance);
        }

        return new Sample(wa, wb, d, new Point2D(u, v), footDistance, new Point2D(fu, fv));
    }

    // The bound over the small triangles of a triangle divided n by n
    private static double Bounded(ReadOnlySpan<double> distance, ReadOnlySpan<Point2D> at, ReadOnlySpan<double> footDistance, ReadOnlySpan<Point2D> foot, int n,
                                  Curvatures curvature, PoleBounds? poles, double limit, bool feetToo)
    {
        double bound = 0.0;
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; a + b < n; b++)
            {
                // The small triangle pointing up, (a, b), (a + 1, b), (a, b + 1), and where there's room the one pointing down
                int i = Index(a, b, n), j = Index(a + 1, b, n), k = Index(a, b + 1, n);
                bound = Math.Max(bound, Smallest(distance, at, footDistance, foot, i, j, k, curvature, poles, limit, feetToo));
                if (a + b + 1 < n)
                {
                    int l = Index(a + 1, b + 1, n);
                    bound = Math.Max(bound, Smallest(distance, at, footDistance, foot, j, k, l, curvature, poles, limit, feetToo));
                }
            }
        }

        return bound;
    }

    // The grid point (a, b) of a triangle divided n by n, in the order Divided fills them
    private static int Index(int a, int b, int n) => a * (n + 1) - a * (a - 1) / 2 + b;

    // A small triangle's bound, the less of its points' parameters' and their feet's: past the limit with the whole
    // triangle's bounds on the surface's derivatives, it's bounded again with the poles' over its own box of parameters,
    // which a short knot span in the whole triangle's box doesn't reach
    private static double Smallest(ReadOnlySpan<double> distance, ReadOnlySpan<Point2D> at, ReadOnlySpan<double> footDistance, ReadOnlySpan<Point2D> foot,
                                   int i, int j, int k, Curvatures curvature, PoleBounds? poles, double limit, bool feetToo)
    {
        double small = Small(distance, at, i, j, k, curvature);
        if (feetToo && small > limit)
        {
            small = Math.Min(small, Small(footDistance, foot, i, j, k, curvature));
        }

        if (small <= limit || poles is null)
        {
            return small;
        }

        small = Math.Min(small, Small(distance, at, i, j, k, Own(poles, at[i], at[j], at[k])));
        return feetToo && small > limit ? Math.Min(small, Small(footDistance, foot, i, j, k, Own(poles, foot[i], foot[j], foot[k]))) : small;
    }

    // The poles' bounds over the box of three points' parameters, or none (infinite) where it's off the knots
    private static Curvatures Own(PoleBounds poles, Point2D a, Point2D b, Point2D c)
    {
        Span<Point2D> three = [a, b, c];
        return FromPoles(poles, three, widen: false) ?? new Curvatures(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
    }

    // A small triangle's bound: its corners' largest distance, plus the interpolation's error over its span in parameters
    private static double Small(ReadOnlySpan<double> distance, ReadOnlySpan<Point2D> at, int i, int j, int k, Curvatures curvature)
    {
        if (at[i].X < curvature.Lo || at[j].X < curvature.Lo || at[k].X < curvature.Lo
            || at[i].X > curvature.Hi || at[j].X > curvature.Hi || at[k].X > curvature.Hi
            || at[i].Y < curvature.VLo || at[j].Y < curvature.VLo || at[k].Y < curvature.VLo
            || at[i].Y > curvature.VHi || at[j].Y > curvature.VHi || at[k].Y > curvature.VHi)
        {
            return double.PositiveInfinity;
        }

        double du = Math.Max(at[i].X, Math.Max(at[j].X, at[k].X)) - Math.Min(at[i].X, Math.Min(at[j].X, at[k].X));
        double dv = Math.Max(at[i].Y, Math.Max(at[j].Y, at[k].Y)) - Math.Min(at[i].Y, Math.Min(at[j].Y, at[k].Y));
        return Math.Max(distance[i], Math.Max(distance[j], distance[k])) + curvature.Error(du, dv);
    }

    // The point's distance from the torus and its foot's parameters, each the branch nearest (u, v): the foot's angle about
    // the axis is the point's, and its angle round the tube the point's about the tube's centre circle there
    private static double TorusFoot(in Torus3D torus, in Point3D q, ref double u, ref double v, out bool footed)
    {
        CoordinateSystem frame = torus.CoordinateSystem;
        double x = (q.X - frame.Origin.X) * frame.XDirection.X + (q.Y - frame.Origin.Y) * frame.XDirection.Y + (q.Z - frame.Origin.Z) * frame.XDirection.Z;
        double y = (q.X - frame.Origin.X) * frame.YDirection.X + (q.Y - frame.Origin.Y) * frame.YDirection.Y + (q.Z - frame.Origin.Z) * frame.YDirection.Z;
        double z = (q.X - frame.Origin.X) * frame.ZDirection.X + (q.Y - frame.Origin.Y) * frame.ZDirection.Y + (q.Z - frame.Origin.Z) * frame.ZDirection.Z;
        double rho = Math.Sqrt(x * x + y * y);
        double fu = Math.Atan2(y, x), fv = Math.Atan2(z, rho - torus.MajorRadius);
        u = fu + 2 * Math.PI * Math.Round((u - fu) / (2 * Math.PI));
        v = fv + 2 * Math.PI * Math.Round((v - fv) / (2 * Math.PI));
        footed = true;
        return Math.Abs(Math.Sqrt((rho - torus.MajorRadius) * (rho - torus.MajorRadius) + z * z) - torus.MinorRadius);
    }

    // The distance from the point to the nearest surface point that Newton's method (Gauss-Newton on the squared distance)
    // reaches from (u, v), each step's point on the surface, so the result is never less than the point's distance; (u, v)
    // becomes that point's parameters. Footed where it's a foot: the point's offset from it square to the surface there, so
    // the distance is the point's from the surface near it, not merely from a point of it
    private static double Projected(FaceSurfaceAdaptor surface, in Point3D point, ref double u, ref double v, double distance, int steps, out bool footed)
    {
        double best = distance;
        double cu = u, cv = v;
        footed = false;
        for (int step = 0; step <= steps; step++)
        {
            surface.D1(cu, cv, out Point3D on, out Vector3D du, out Vector3D dv);
            var r = new Vector3D(point, on);
            double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv);
            double ru = du.Dot(r), rv = dv.Dot(r);
            // Square to both directions, to a part in a million of the offset (or on the surface)
            double offset = Math.Sqrt(r.Dot(r));
            if (Math.Abs(ru) <= Square * Math.Sqrt(a) * offset + 1e-15 && Math.Abs(rv) <= Square * Math.Sqrt(c) * offset + 1e-15)
            {
                footed = true;
                break;
            }

            double det = a * c - b * b;
            if (step == steps || !(Math.Abs(det) > 1e-300))
            {
                break;
            }

            double stepU = (b * rv - c * ru) / det, stepV = (b * ru - a * rv) / det;
            // A step that overshoots, as near a hard bend, is halved until it brings the point nearer
            double next = point.DistanceTo(surface.Value(cu + stepU, cv + stepV));
            for (int half = 0; half < 6 && !(next < best); half++)
            {
                stepU *= 0.5;
                stepV *= 0.5;
                next = point.DistanceTo(surface.Value(cu + stepU, cv + stepV));
            }

            if (!(next < best))
            {
                break;
            }

            cu += stepU;
            cv += stepV;
            (best, u, v) = (next, cu, cv);
        }

        return best;
    }

    // How square to the surface a point's offset from its foot must be: the cosine of the angle from square
    private const double Square = 1e-6;

    internal enum BoundKind
    {
        None,
        Plane,
        Cylinder,
        Sphere,
        Cone,
    }

    // A surface whose distance from a triangle is found or bounded in closed form
    internal readonly record struct Bound(BoundKind Kind, Point3D Origin, Direction3D Axis, double Radius, double Sin, double Cos)
    {
        public static Bound Plane(in Plane3D plane) => new(BoundKind.Plane, plane.Origin, plane.Axis.Direction, 0, 0, 1);

        public static Bound Cylinder(in Cylinder3D cylinder) => new(BoundKind.Cylinder, cylinder.Origin, cylinder.Axis.Direction, cylinder.Radius, 0, 1);

        public static Bound Sphere(in Sphere3D sphere) => new(BoundKind.Sphere, sphere.Origin, default, sphere.Radius, 0, 1);

        public static Bound Cone(in Cone3D cone) =>
            new(BoundKind.Cone, cone.Origin, cone.Axis.Direction, cone.ReferenceRadius, Math.Sin(cone.SemiAngle.Radians), Math.Cos(cone.SemiAngle.Radians));

        // The triangle's distance from the surface (a bound, for a cone), or null where the closed form doesn't hold (a
        // cone's triangle reaching past its apex, or one about its axis); in distance the furthest point of it measured, the
        // same but on a cone, where it's the furthest of the samples from the generator square below it
        public double? Of(ReadOnlySpan<Point3D> corners, out double distance)
        {
            double? exact = Exact(corners, out double? measured);
            distance = measured ?? exact ?? 0.0;
            return exact;
        }

        private double? Exact(ReadOnlySpan<Point3D> corners, out double? measured)
        {
            measured = null;
            switch (Kind)
            {
                case BoundKind.Plane:
                {
                    double most = 0.0;
                    foreach (Point3D p in corners)
                    {
                        most = Math.Max(most, Math.Abs(Height(p)));
                    }

                    return most;
                }
                case BoundKind.Sphere:
                {
                    // Inside: R less the least distance from the centre; outside: the furthest corner
                    double outside = 0.0;
                    foreach (Point3D p in corners)
                    {
                        outside = Math.Max(outside, p.DistanceTo(Origin) - Radius);
                    }

                    return Math.Max(outside, Radius - Nearest(Origin, corners[0], corners[1], corners[2]));
                }
                case BoundKind.Cylinder:
                {
                    // The same across the axis: the triangle seen along the axis, a point being its distance from it
                    Span<Point3D> across = stackalloc Point3D[3];
                    double outside = 0.0;
                    for (int k = 0; k < 3; k++)
                    {
                        across[k] = Across(corners[k]);
                        outside = Math.Max(outside, new Vector3D(across[k].X, across[k].Y, across[k].Z).Magnitude - Radius);
                    }

                    return Math.Max(outside, Radius - Nearest(new Point3D(0, 0, 0), across[0], across[1], across[2]));
                }
                default:
                    return Cone(corners, out measured);
            }
        }

        // The point less its height along the axis, from the axis's origin: its position across the axis
        private Point3D Across(in Point3D p)
        {
            double z = Height(p);
            return new Point3D(p.X - Origin.X - z * Axis.X, p.Y - Origin.Y - z * Axis.Y, p.Z - Origin.Z - z * Axis.Z);
        }

        private double Height(in Point3D p) =>
            (p.X - Origin.X) * Axis.X + (p.Y - Origin.Y) * Axis.Y + (p.Z - Origin.Z) * Axis.Z;

        // A cone's bound: the concave signed distance under its tangent plane, at the furthest inside of the samples. The
        // surface's radius R + z tan α runs negative on its other nappe, where a face of a cone whose reference circle is its
        // apex lies: there the same holds with the radius's sign turned, which the triangle's middle decides
        private double? Cone(ReadOnlySpan<Point3D> corners, out double? measured)
        {
            var mid = new Point3D((corners[0].X + corners[1].X + corners[2].X) / 3, (corners[0].Y + corners[1].Y + corners[2].Y) / 3,
                                  (corners[0].Z + corners[1].Z + corners[2].Z) / 3);
            Bound nappe = Height(mid) * Sin + Radius * Cos < 0 ? this with { Radius = -Radius, Sin = -Sin } : this;
            return nappe.OnNappe(corners, out measured);
        }

        private double? OnNappe(ReadOnlySpan<Point3D> corners, out double? measured)
        {
            measured = null;
            double furthest = 0.0;
            Point3D touch = default;
            double atTouch = double.NegativeInfinity;
            Vector3D gradient = default;
            foreach ((double a, double b, double c) in Samples)
            {
                var point = new Point3D(a * corners[0].X + b * corners[1].X + c * corners[2].X,
                                        a * corners[0].Y + b * corners[1].Y + c * corners[2].Y,
                                        a * corners[0].Z + b * corners[1].Z + c * corners[2].Z);
                // A sample on the axis has no gradient: another is taken
                if (Signed(point, out Vector3D g, wanted: true) is not double f)
                {
                    continue;
                }

                // The distance from this nappe's generator; the other nappe is beyond the plane through the apex square to the
                // axis, so where the point is nearer this nappe than that plane, it's the cone's distance
                if (Sin == 0 || Math.Abs(f) <= (Height(point) * Sin + Radius * Cos) / Math.Abs(Sin))
                {
                    furthest = Math.Max(furthest, Math.Abs(f));
                }
                if (f > atTouch)
                {
                    (touch, atTouch, gradient) = (point, f, g);
                }
            }

            if (double.IsNegativeInfinity(atTouch))
            {
                return null;
            }

            double over = double.NegativeInfinity, least = double.PositiveInfinity;
            foreach (Point3D p in corners)
            {
                if (Signed(p, out _, wanted: false) is not double f)
                {
                    return null;
                }

                least = Math.Min(least, f);
                over = Math.Max(over, gradient.Dot(new Vector3D(touch, p)));
            }

            measured = furthest;
            return Math.Max(Math.Max(0.0, atTouch + over), Math.Max(0.0, -least));
        }

        // A point's signed distance from the cone, positive inside, and its gradient; null where it isn't defined. It's the
        // distance from the generator on the point's side, which is no less than the surface's while the foot of the
        // perpendicular is on this nappe, short of the apex: t sin α + R > 0, t the foot along the generator from the
        // reference circle, which is ρ sin² α + cos α (z sin α + R cos α); with ρ ≥ 0, z sin α + R cos α > 0 at the corners,
        // which is linear, keeps every point of the triangle so
        private double? Signed(in Point3D p, out Vector3D gradient, bool wanted)
        {
            gradient = default;
            double z = Height(p);
            Point3D across = Across(p);
            var radial = new Vector3D(across.X, across.Y, across.Z);
            double rho = radial.Magnitude;
            // At the apex itself (a corner there) the foot is the apex, on the surface
            if (!(z * Sin + Radius * Cos > -1e-7 * Math.Max(1.0, Math.Abs(Radius))))
            {
                return null;
            }

            if (!wanted)
            {
                return (Radius - rho) * Cos + z * Sin;
            }

            if (!(rho > 1e-12 * Math.Max(1.0, Radius)))
            {
                return null;
            }

            var outwards = radial / rho;
            gradient = new Vector3D(Sin * Axis.X - Cos * outwards.X, Sin * Axis.Y - Cos * outwards.Y, Sin * Axis.Z - Cos * outwards.Z);
            return (Radius - rho) * Cos + z * Sin;
        }

        // The least distance from the point to the triangle: to its plane where the foot is inside it, else to its sides
        private static double Nearest(in Point3D p, in Point3D a, in Point3D b, in Point3D c)
        {
            var ab = new Vector3D(a, b);
            var ac = new Vector3D(a, c);
            Vector3D normal = ab.Cross(ac);
            double size = normal.Magnitude;
            if (size > 1e-300)
            {
                normal /= size;
                var ap = new Vector3D(a, p);
                double h = ap.Dot(normal);
                var foot = new Vector3D(ap.X - h * normal.X, ap.Y - h * normal.Y, ap.Z - h * normal.Z);
                // Inside where the foot is on the inner side of all three sides
                var bc = new Vector3D(b, c);
                var bp = new Vector3D(b, new Point3D(a.X + foot.X, a.Y + foot.Y, a.Z + foot.Z));
                var cp = new Vector3D(c, new Point3D(a.X + foot.X, a.Y + foot.Y, a.Z + foot.Z));
                var ca = new Vector3D(c, a);
                if (ab.Cross(foot).Dot(normal) >= 0 && bc.Cross(bp).Dot(normal) >= 0 && ca.Cross(cp).Dot(normal) >= 0)
                {
                    return Math.Abs(h);
                }
            }

            return Math.Min(ToSegment(p, a, b), Math.Min(ToSegment(p, b, c), ToSegment(p, c, a)));
        }

        private static double ToSegment(in Point3D p, in Point3D a, in Point3D b)
        {
            var ab = new Vector3D(a, b);
            double length = ab.Dot(ab);
            double t = length > 0 ? Math.Clamp(new Vector3D(a, p).Dot(ab) / length, 0.0, 1.0) : 0.0;
            return p.DistanceTo(new Point3D(a.X + t * ab.X, a.Y + t * ab.Y, a.Z + t * ab.Z));
        }
    }
}

/// <summary>Kerf: a face's mesh measured against its surface (<see cref="MeshDeviation"/>).</summary>
/// <param name="Bound">The most the mesh can be from the surface.</param>
/// <param name="Limit">The deflection the mesh was kept to.</param>
/// <param name="Footed">The furthest point of the mesh from its foot on the surface: a distance from the surface.</param>
/// <param name="Unfooted">The furthest point of the mesh whose foot wasn't found, from the point of the surface it reached: at most its distance.</param>
/// <param name="Proven">Whether the bound is proven: false where the surface's second derivatives were sampled, as on an offset surface.</param>
/// <param name="Kind">What <paramref name="Footed"/> is: the surface's distance itself, at least it, or a foot's only.</param>
internal readonly record struct MeshMeasure(double Bound, double Limit, double Footed, double Unfooted, bool Proven, FootKind Kind)
{
    /// <summary>The furthest a node of the face's edges is from the surface: the mesh shares it with the face beside (decision 84401).</summary>
    public double Edges { get; init; }

    /// <summary>The deflection the mesh was made to where the edges' tolerances raise it over the limit; 0 where they don't.</summary>
    public double Raised { get; init; }

    /// <summary>Whether a point of the mesh was measured further than the limit, not only its bound.</summary>
    public bool Strays => Footed > Limit || Unfooted > Limit;
}

/// <summary>Kerf: what a mesh's furthest point measured is (<see cref="MeshMeasure"/>).</summary>
internal enum FootKind
{
    /// <summary>Its distance from the surface, in closed form.</summary>
    Exact,

    /// <summary>A bound below its distance from the surface, proved from the poles over the whole surface.</summary>
    AtLeast,

    /// <summary>Its distance from its foot, which is nearest about it but not proved nearest over the whole surface.</summary>
    Local,
}
