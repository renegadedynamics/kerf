// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Measurement.Distance.Helicoids;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 11401): pairs of a thread, answered by the screw that carries their shapes into themselves. Where one of
/// the pair is a ruled helicoid face or a helix edge (<see cref="Helicoids"/>), both are taken as strips of its screw: a
/// helicoid face of the same screw, a helix, an edge on such a face, a coaxial cylinder's face, a coaxial circle, a line in
/// a meridian; and a plane square to the axis or a coaxial cone by its edges, as their nearest points to a whole strip are
/// on their boundaries. The strips' least distance is proved (<see cref="Helicoids.Nearest"/>); where the nearest pair of
/// two faces or edges is found inside both, it is the pair's, proved to the tolerance.
/// </summary>
/// <remarks>
/// Why a plane or cone's nearest point to a whole strip is on its boundary: the distance to a strip turned through every
/// angle is the same along each screw path, so its gradient (a unit vector) is square to the path, whose part along the
/// meridian's radius and the axis is (0, 0) only where the gradient runs round the axis, which isn't square to the path.
/// Seen in the meridian, as (radius, height less rise), the distance has no stationary point; a plane square to the axis
/// (in polar coordinates) and a cone (along and round it) map onto the meridian with a non-zero Jacobian, so neither has a
/// local least inside it but on the axis, where a plane's point is taken too. A cylinder maps onto a line, so it is a strip.
/// </remarks>
internal static partial class PairNearest
{
    // A shape's part as a strip of the screw, and where the strip's (s, θ) is on the shape (null: a bound only)
    private sealed record Piece(Strip Strip, Func<double, double, (double U, double V)>? Place);

    /// <summary>
    /// The pair by its screw, where one of them is a helicoid face or a helix edge; null where it isn't, or the other can't
    /// be taken as a strip of it (another pitch, axis or hand), when the pair is searched as before. Its bound below the
    /// pair's distance is given in <paramref name="floor"/> whatever is returned.
    /// </summary>
    private static Outcome? ByScrew(Element ea, Element eb, in Shape a, in Shape b, double limit, double tolerance, out double floor)
    {
        floor = 0;
        Screw? first = Anchor(a), second = Anchor(b);
        if (first is null && second is null)
        {
            floor = double.NaN;
            return null;
        }

        // Each one's screw in turn, the first that proves the pair; else the higher bound of those that take both
        foreach (Screw? candidate in new[] { first, second })
        {
            if (candidate is not { } screw)
            {
                continue;
            }

            bool roundA = false, roundB = false;
            List<Piece>? pa = Pieces(ea, a, screw, ref roundA), pb = Pieces(eb, b, screw, ref roundB);
            if (pa is not null && pb is null && eb.Analytic?.GetType() == SurfaceKind.Plane || pb is not null && pa is null && ea.Analytic?.GetType() == SurfaceKind.Plane)
            {
                // A plane face the screw doesn't carry (a block's side, seen at any angle): no nearer than its plane is to
                // the other's strips, in closed form
                Plane3D plane = (pa is null ? ea : eb).Analytic!.Plane();
                double apart = (pa ?? pb)!.Min(x => Helicoids.FromPlane(x.Strip, screw, plane));
                floor = Math.Max(floor, apart);
                if (apart >= limit - tolerance)
                {
                    return new Outcome(null, null, limit, true, limit, ProvedTo: Math.Max(tolerance, limit - Math.Min(apart, limit)));
                }

                continue;
            }

            if (pa is null || pb is null || roundA && roundB)
            {
                continue;
            }

            if (Measure(ea, eb, pa, pb, roundA, roundB, screw, limit, tolerance, out double bound) is { } proved)
            {
                floor = bound;
                return proved;
            }

            floor = Math.Max(floor, bound);
        }

        return null;
    }

    // The pair's strips measured: the least of their bounds, and the nearest pair of their families found inside both
    private static Outcome? Measure(Element ea, Element eb, List<Piece> pa, List<Piece> pb, bool roundA, bool roundB, in Screw screw, double limit,
                                    double tolerance, out double floor)
    {
        floor = 0;
        double lower = double.PositiveInfinity, best = limit;
        Foot? fa = null, fb = null;
        foreach (Piece x in pa)
        {
            foreach (Piece y in pb)
            {
                Strip sx = roundB ? x.Strip.Whole() : x.Strip, sy = roundA ? y.Strip.Whole() : y.Strip;
                double deviation = sx.Deviation + sy.Deviation;
                if (Helicoids.Nearest(sx, sy, screw.C, limit + deviation) is not var (low, near, s, t, delta))
                {
                    return null;
                }

                lower = Math.Min(lower, low - deviation);
                if (near < best + deviation && x.Place is { } placeX && y.Place is { } placeY && !roundA && !roundB
                    && Realise(ea, eb, sx, sy, placeX, placeY, s, t, delta, best - tolerance) is var (ra, rb, d) && ra is not null)
                {
                    (best, fa, fb) = (d, ra, rb);
                }
            }
        }

        floor = Math.Max(0, lower);
        double proof = Math.Max(tolerance, Share * best);
        if (floor < best - proof)
        {
            return null;
        }

        // The strips' least is the pair's to within the proof, and no pair is nearer than it
        return new Outcome(fa, fb, best, true, best, ProvedTo: Math.Max(tolerance, best - floor));
    }

    /// <summary>
    /// The pair's screw outcome where it proves the pair; else, where one of them is a thread's shape, the search's, proved
    /// to the higher of the screw's bound and what the search's own bounds proved, in place of its share (decisions 11401, 11403);
    /// null where neither is a thread's shape.
    /// </summary>
    private static Outcome? WithScrew(Element ea, Element eb, in Shape a, in Shape b, double limit, double tolerance, Func<Outcome> search)
    {
        if (ByScrew(ea, eb, a, b, limit, tolerance, out double floor) is { } proved)
        {
            return proved;
        }

        if (double.IsNaN(floor))
        {
            return null;
        }

        Outcome found = search();
        if (!double.IsNaN(found.Searched))
        {
            floor = Math.Max(floor, found.Searched);
        }

        if (found.Proven)
        {
            double proof = double.IsNaN(found.ProvedTo) ? Math.Max(tolerance, Share * found.Distance) : found.ProvedTo;
            return floor > found.Distance - proof ? found with { ProvedTo = Math.Max(tolerance, found.Distance - Math.Min(floor, found.Distance)) } : found;
        }

        double raised = Math.Max(found.Lower, Math.Min(floor, found.Distance));
        bool proven = raised >= found.Distance - Math.Max(tolerance, Share * found.Distance);
        return found with
        {
            Lower = proven ? found.Distance : raised, Proven = proven,
            ProvedTo = proven ? Math.Max(tolerance, found.Distance - raised) : found.ProvedTo,
        };
    }

    // The screw of a helicoid face, a helix edge or an edge on a helicoid face; none for a curve that doesn't rise (a circle
    // drawn as a B-spline fits a screw that only turns)
    private static Screw? Anchor(in Shape s)
    {
        Screw? screw = null;
        if (s.Type == ShapeType.Face)
        {
            // A helicoid's own, else one of its edges': a crest's cylinder or a chamfer's cone cut by the thread
            Face face = ShapeCasts.Face(s);
            screw = SheetOf(face, null)?.Screw;
            if (screw is null)
            {
                foreach (Edge e in face.Explore<Edge>())
                {
                    if (!Tool.Degenerated(e) && Anchor(e) is { } edges)
                    {
                        return edges;
                    }
                }
            }
        }
        else if (s.Type == ShapeType.Edge)
        {
            Edge e = ShapeCasts.Edge(s);
            screw = HelixOf(e, null)?.Screw is { } h && Rises(h) ? h : SheetUnder(e);
        }

        return screw is { } found && Rises(found) ? found : null;
    }

    private static bool Rises(in Screw screw) => Math.Abs(screw.C) > 1e-6;

    /// <summary>
    /// A bound below a point's distance from an edge where the edge is a helix or lies on a helicoid face (decision 11401),
    /// for pairs no further than <paramref name="limit"/>; null where it isn't.
    /// </summary>
    public static double? ScrewFloor(in Point3D point, in Edge edge, double limit)
    {
        if ((HelixOf(edge, null)?.Screw ?? SheetUnder(edge)) is not { } screw || EdgeStrip(edge, screw) is not { } strip)
        {
            return null;
        }

        Strip at = PointOf(point, screw);
        return Helicoids.Nearest(at, strip, screw.C, limit + strip.Deviation) is var (low, _, _, _, _) ? Math.Max(0, low - strip.Deviation) : null;
    }

    // The screw of a helicoid face an edge has a pcurve on
    internal static Screw? SheetUnder(in Edge e)
    {
        Curve2D? c = null;
        Surface? surface = null;
        var l = new Placement();
        double first = 0, last = 0;
        for (int i = 1; i <= 4; i++)
        {
            Curve2D? before = c;
            Tool.CurveOnSurface(e, ref c, ref surface, ref l, ref first, ref last, i);
            if (c is null || i > 1 && ReferenceEquals(c, before))
            {
                return null;
            }

            if (surface is BSplineSurface && SheetOf(surface, l, null) is { } sheet)
            {
                return sheet.Screw;
            }
        }

        return null;
    }

    /// <summary>
    /// A shape as strips of the screw, with how to place a strip's point on it where it can be; null where it can't be
    /// taken so. A plane square to the axis or a coaxial cone is its edges' strips (and the axis's point in it), and
    /// <paramref name="round"/> says so: the other is then taken whole.
    /// </summary>
    private static List<Piece>? Pieces(Element element, in Shape shape, in Screw screw, ref bool round)
    {
        if (shape.Type == ShapeType.Edge)
        {
            Edge e = ShapeCasts.Edge(shape);
            if (HelixOf(e, screw) is var (_, strip, u0, theta0, k))
            {
                return [new Piece(strip, (_, theta) => (u0 + (theta - theta0) / k, 0))];
            }

            return EdgeStrip(e, screw) is { } other ? [new Piece(other, null)] : null;
        }

        if (shape.Type != ShapeType.Face)
        {
            return null;
        }

        Face face = ShapeCasts.Face(shape);
        if (SheetOf(face, screw) is { } sheet)
        {
            double u0 = element.U0, u1 = element.U1, v0 = element.V0, v1 = element.V1;
            Strip strip = sheet.Over(u0, u1, v0, v1, 0);
            (double a0, double a1) = sheet.AcrossU ? (u0, u1) : (v0, v1);
            return [new Piece(strip, (s, theta) => sheet.Parameters(a0, a1, s, theta))];
        }

        if (CylinderOf(face, screw) is { } cylinder)
        {
            return [new Piece(cylinder, null)];
        }

        if (!RoundAboutAxis(element, face, screw, out Point3D? onAxis))
        {
            return null;
        }

        var pieces = new List<Piece>();
        foreach (Edge e in face.Explore<Edge>())
        {
            if (Tool.Degenerated(e))
            {
                continue;
            }

            if (EdgeStrip(e, screw) is not { } strip)
            {
                return null;
            }

            pieces.Add(new Piece(strip, null));
        }

        if (onAxis is { } point)
        {
            pieces.Add(new Piece(PointOf(point, screw), null));
        }

        round = true;
        return pieces;
    }

    // An edge as a strip: a helix, an edge on a helicoid face, a coaxial circle, a line in a meridian
    private static Strip? EdgeStrip(in Edge e, in Screw screw) =>
        HelixOf(e, screw)?.Strip ?? CircleOf(e, screw) ?? MeridianLineOf(e, screw) ?? OnSheetOf(e, screw) ?? RoundOf(e, screw);

    // Whether a face is a plane square to the screw's axis or a cone about it, each to within 1e-9; and where the axis meets
    // it inside the face (the plane's point on the axis, the cone's apex), where it does: an unclassified point fails
    private static bool RoundAboutAxis(Element element, in Face face, in Screw screw, out Point3D? onAxis)
    {
        onAxis = null;
        if (element.Analytic is not { } s)
        {
            return false;
        }

        switch (s.GetType())
        {
            case SurfaceKind.Plane:
            {
                Plane3D pl = s.Plane();
                var n = new Vector3D(pl.Axis.Direction);
                if (n.Crossed(screw.A).Magnitude > 1e-9)
                {
                    return false;
                }

                double h = new Vector3D(screw.O, pl.Location).Dot(n) / n.Dot(screw.A);
                Point3D p = screw.O.Translated(screw.A * h);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(pl, p, out double u, out double v);
                return Axial(element, u, v, p, out onAxis);
            }
            case SurfaceKind.Cone:
            {
                Cone3D co = s.Cone();
                var dir = new Vector3D(co.Axis.Direction);
                var off = new Vector3D(screw.O, co.Location);
                if (dir.Crossed(screw.A).Magnitude > 1e-9 || (off - screw.A * off.Dot(screw.A)).Magnitude > 1e-9 * (1 + co.RefRadius)
                    || Math.Abs(Math.Sin(co.SemiAngle)) < 1e-6)
                {
                    return false;
                }

                Point3D apex = co.Apex;
                global::Kerf.Engine.Geometry.ElSLib.Parameters(co, apex, out double u, out double v);
                return Axial(element, u, v, apex, out onAxis);
            }
            default:
                return false;
        }
    }

    private static bool Axial(Element element, double u, double v, in Point3D p, out Point3D? onAxis)
    {
        onAxis = null;
        if (u < element.U0 - 1e-9 || u > element.U1 + 1e-9 || v < element.V0 - 1e-9 || v > element.V1 + 1e-9)
        {
            return true;
        }

        Containment state = element.Classify(u, v);
        if (state == Containment.Unknown)
        {
            return false;
        }

        if (state is Containment.In or Containment.On)
        {
            onAxis = p;
        }

        return true;
    }

    // The nearest pair's family (every angle both strips hold at Δ apart) tried at angles along it for a pair inside both
    // shapes: the nearest such, under the limit; nulls where none is
    private static (Foot? A, Foot? B, double D) Realise(Element ea, Element eb, in Strip sa, in Strip sb, Func<double, double, (double U, double V)> placeA,
                                                       Func<double, double, (double U, double V)> placeB, double s, double t, double delta, double under)
    {
        double lo = Math.Max(sa.T0, sb.T0 - delta), hi = Math.Min(sa.T1, sb.T1 - delta);
        if (!(lo <= hi + 1e-12))
        {
            return (null, null, double.PositiveInfinity);
        }

        Foot? fa = null, fb = null;
        double best = under;
        const int n = 16;
        for (int i = 0; i <= n; i++)
        {
            // From the middle out, so a pair inside both is met early
            int j = i % 2 == 0 ? n / 2 + i / 2 : n / 2 - (i + 1) / 2;
            double theta = lo + (hi - lo) * j / n;
            var (ua, va) = placeA(s, theta);
            var (ub, vb) = placeB(t, theta + delta);
            if (!Inside(ea, ua, va) || !Inside(eb, ub, vb))
            {
                continue;
            }

            Point3D pa = ea.Own(ua, va), pb = eb.Own(ub, vb);
            double d = pa.DistanceTo(pb);
            if (d < best)
            {
                (best, fa, fb) = (d, new Foot(ua, va, pa), new Foot(ub, vb, pb));
                break;
            }
        }

        return (fa, fb, best);
    }
}
