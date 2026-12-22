// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Measurement.Distance.Helicoids;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 2750): pairs of a thread, answered by the screw that carries their shapes into themselves. Where one of
/// the pair is a ruled helicoid face or a helix edge (<see cref="Helicoids"/>), both are taken as strips of its screw: a
/// helicoid face of the same screw, a helix, an edge on such a face, a coaxial cylinder's face, a coaxial circle, a line in
/// a meridian. The strips' least distance is proved (<see cref="Helicoids.Nearest"/>); where the nearest pair of two faces
/// or edges is found inside both, it is the pair's, proved to the tolerance.
/// </summary>
/// <remarks>
/// A plane square to the axis or a coaxial cone is turned about the axis, not screwed along it. The distance to a strip
/// turned through every angle is the same along each screw path, so its gradient (a unit vector) is square to the path,
/// and seen in the meridian, as (radius, height less rise), it has no stationary point where it is positive; such a face
/// maps onto the meridian with a Jacobian that doesn't vanish, so where the strip doesn't meet the face its least over the
/// face is on the face's edges. That it doesn't meet the face is proved, not assumed (the review of 2750 found the bound
/// false where the strip crossed a plane inside it): the whole strip meets the face's surface in one arc (each profile
/// point reaches the plane's height, or the cone's radius, at one angle), which enters the face only across an edge, which
/// the edges' bounds would show, or from an end inside it, which is classified. Where it may meet, the bound is nothing.
/// </remarks>
internal static partial class PairNearest
{
    // A shape's part as a strip of the screw, and where the strip's (s, θ) is on the shape (null: a bound only); or a plane
    // square to the axis or a coaxial cone, by its edges' strips
    private sealed record Piece(Strip Strip, Func<double, double, (double U, double V)>? Place, Round? Round = null);

    // A plane square to the axis (Plane, at height H on it) or a coaxial cone (radius R0 + v Sine at height H + v Rise along
    // the axis, v in [V0, V1]), its face's element and its edges' strips, each with how far the face's own boundary along it
    // may be from its curve (EdgeGaps.Band, decision 2949)
    private sealed record Round(Element Element, List<(Strip Strip, double Band)> Edges, Plane3D? Plane, Cone3D? Cone, double H, double R0, double Sine, double Rise,
                                double V0, double V1, double Misaligned);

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

            List<Piece>? pa = Pieces(ea, a, screw), pb = Pieces(eb, b, screw);
            if (pa is not null && pb is null && eb.Analytic?.GetType() == SurfaceKind.Plane || pb is not null && pa is null && ea.Analytic?.GetType() == SurfaceKind.Plane)
            {
                // A plane face the screw doesn't carry (a block's side, seen at any angle): no nearer than its plane is to
                // the other's strips, in closed form
                Plane3D plane = (pa is null ? ea : eb).Analytic!.Plane();
                double apart = (pa ?? pb)!.Min(x => Helicoids.FromPlane(x.Strip, screw, plane));
                floor = Math.Max(floor, apart);
                if (apart >= limit - tolerance)
                {
                    // The whole plane against strips holding the other's whole region: its faces' boundaries aren't read
                    return new Outcome(null, null, limit, true, limit, Floor: Bound.Of(apart), Whole: true);
                }

                continue;
            }

            if (pa is null || pb is null || pa.Any(x => x.Round is not null) && pb.Any(y => y.Round is not null))
            {
                continue;
            }

            if (Measure(ea, eb, pa, pb, screw, limit, tolerance, out double bound) is { } proved)
            {
                floor = bound;
                return proved;
            }

            floor = Math.Max(floor, bound);
        }

        return null;
    }

    // The pair's strips measured: the least of their bounds, and the nearest pair of their families found inside both
    private static Outcome? Measure(Element ea, Element eb, List<Piece> pa, List<Piece> pb, in Screw screw, double limit, double tolerance,
                                    out double floor)
    {
        floor = 0;
        double lower = double.PositiveInfinity, best = limit;
        Foot? fa = null, fb = null;
        foreach (Piece x in pa)
        {
            foreach (Piece y in pb)
            {
                if ((x.Round ?? y.Round) is { } round)
                {
                    if (RoundFloor(round, x.Round is null ? x.Strip : y.Strip, screw, limit) is not { } bound)
                    {
                        return null;
                    }

                    lower = Math.Min(lower, bound);
                    continue;
                }

                Strip sx = x.Strip, sy = y.Strip;
                double deviation = sx.Deviation + sy.Deviation;
                if (Helicoids.Nearest(sx, sy, screw.C, limit + deviation) is not var (low, near, s, t, delta))
                {
                    return null;
                }

                lower = Math.Min(lower, low - deviation);
                if (near < best + deviation && x.Place is { } placeX && y.Place is { } placeY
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

        // The strips' least is the pair's to within the proof, and no pair is nearer than it. Each strip holds its shape's
        // whole region (a face's over its parameters' box, which holds its pcurves; an edge's within its curve's proved
        // distance from it), and a round face's bound has its edges' gaps taken off: so the bound is the faces' own, not
        // their edges' curves', and their gaps aren't added again (decision 2949)
        return new Outcome(fa, fb, best, true, best, Floor: Bound.Of(floor), Whole: true);
    }

    /// <summary>
    /// The pair's screw outcome where it proves the pair; else, where one of them is a thread's shape, the search's, proved
    /// to the higher of the screw's bound and what the search's own bounds proved, in place of its share (decisions 2750, 2752);
    /// null where neither is a thread's shape.
    /// </summary>
    private static Outcome? WithScrew(Element ea, Element eb, in Shape a, in Shape b, double limit, double tolerance, Func<Outcome> search)
    {
        if (ByScrew(ea, eb, a, b, limit, tolerance, out double floor) is { } proved && !IsSideUndecided(ea, eb))
        {
            return proved;
        }

        if (double.IsNaN(floor) || IsSideUndecided(ea, eb))
        {
            return null;
        }

        // The higher of the screw's bound and the search's own, each a floor over the pair (decision 2852); a search not
        // proven contributes its lower bound, not a floor
        Outcome found = search();
        if (found.Proven)
        {
            return found with { Floor = Bound.Of(Math.Max(floor, FloorOf(found, tolerance))) };
        }

        double raised = Math.Max(found.Lower, Math.Min(floor, found.Distance));
        bool proven = raised >= found.Distance - Math.Max(tolerance, Share * found.Distance);
        return found with { Lower = proven ? found.Distance : raised, Proven = proven, Floor = proven ? Bound.Of(Math.Max(raised, floor)) : Bound.None };
    }

    // The screw of a helicoid face, a helix edge or an edge on a helicoid face; none for a curve that doesn't rise (a circle
    // drawn as a B-spline fits a screw that only turns)
    private static Screw? Anchor(in Shape s)
    {
        Screw? screw = null;
        if (s.Type == ShapeKind.Face)
        {
            // A helicoid's own, else one of its edges': a crest's cylinder or a chamfer's cone cut by the thread
            Face face = ShapeCasts.Face(s);
            screw = SheetOf(face, null)?.Screw;
            if (screw is null)
            {
                foreach (Edge e in face.SubShapes<Edge>())
                {
                    if (!Tool.Degenerated(e) && Anchor(e) is { } edges)
                    {
                        return edges;
                    }
                }
            }
        }
        else if (s.Type == ShapeKind.Edge)
        {
            Edge e = ShapeCasts.Edge(s);
            screw = HelixOf(e, null)?.Screw is { } h && Rises(h) ? h : SheetUnder(e);
        }

        return screw is { } found && Rises(found) ? found : null;
    }

    private static bool Rises(in Screw screw) => Math.Abs(screw.C) > 1e-6;

    /// <summary>
    /// A bound below a point's distance from an edge where the edge is a helix or lies on a helicoid face (decision 2750),
    /// for pairs no further than <paramref name="limit"/>; null where it isn't.
    /// </summary>
    public static double? ScrewFloor(in Point3D point, in Edge edge, double limit, DistanceWork? work = null)
    {
        // Kerf (decision 3072): the edge's screw and strip, made once for a computation's pairs where it shares them
        if ((work is null ? EdgeScrew(edge) : work.ScrewOf(edge, EdgeScrew)) is not { } found)
        {
            return null;
        }

        var (screw, strip) = found;

        Strip at = PointOf(point, screw);
        return Helicoids.Nearest(at, strip, screw.C, limit + strip.Deviation) is var (low, _, _, _, _) ? Math.Max(0, low - strip.Deviation) : null;
    }

    // The edge's screw (its own as a helix, or a helicoid face's it lies on) and its strip of it; null where it has none
    private static (Screw Screw, Strip Strip)? EdgeScrew(Edge edge) =>
        (HelixOf(edge, null)?.Screw ?? SheetUnder(edge)) is { } screw && EdgeStrip(edge, screw) is { } strip ? (screw, strip) : null;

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
    /// taken so. A plane square to the axis or a coaxial cone is its edges' strips (<see cref="Round"/>).
    /// </summary>
    private static List<Piece>? Pieces(Element element, in Shape shape, in Screw screw)
    {
        if (shape.Type == ShapeKind.Edge)
        {
            Edge e = ShapeCasts.Edge(shape);
            if (HelixOf(e, screw) is var (_, strip, u0, theta0, k))
            {
                return [new Piece(strip, (_, theta) => (u0 + (theta - theta0) / k, 0))];
            }

            return EdgeStrip(e, screw) is { } other ? [new Piece(other, null)] : null;
        }

        if (shape.Type != ShapeKind.Face)
        {
            return null;
        }

        Face face = ShapeCasts.Face(shape);
        if (SheetOf(face, screw) is { } sheet)
        {
            double u0 = element.U0, u1 = element.U1, v0 = element.V0, v1 = element.V1;
            if (sheet.Over(u0, u1, v0, v1, 0) is not { } strip)
            {
                return null;
            }

            (double a0, double a1) = sheet.AcrossU ? (u0, u1) : (v0, v1);
            return [new Piece(strip, (s, theta) => sheet.Parameters(a0, a1, s, theta))];
        }

        if (CylinderOf(face, screw) is { } cylinder)
        {
            return [new Piece(cylinder, null)];
        }

        return RoundFace(element, face, screw) is { } round ? [new Piece(default, null, round)] : null;
    }

    // An edge as a strip: a helix, an edge on a helicoid face, a coaxial circle, a line in a meridian
    private static Strip? EdgeStrip(in Edge e, in Screw screw) =>
        HelixOf(e, screw)?.Strip ?? CircleOf(e, screw) ?? MeridianLineOf(e, screw) ?? OnSheetOf(e, screw) ?? RoundOf(e, screw);

    // A plane square to the screw's axis or a cone about it, each to within 1e-8 (how far its points can be from the coaxial
    // one's, which the arc is worked out on, and which its edges must be proved apart by besides), with its edges' strips;
    // null where an edge can't be taken as one
    private static Round? RoundFace(Element element, in Face face, in Screw screw)
    {
        if (element.Analytic is not { } s)
        {
            return null;
        }

        Round? round = null;
        switch (s.GetType())
        {
            case SurfaceKind.Plane:
            {
                Plane3D pl = s.Plane();
                var n = new Vector3D(pl.Axis.Direction);
                double most = 0;
                foreach (double u in new[] { element.U0, element.U1 })
                {
                    foreach (double v in new[] { element.V0, element.V1 })
                    {
                        most = Math.Max(most, screw.Of(global::Kerf.Engine.Geometry.ElSLib.Value(u, v, pl)).Rho);
                    }
                }

                // Tilted, its points are off the square plane through its axis's point by up to the tilt times their radius
                double misaligned = n.Cross(screw.A).Magnitude * most;
                if (!(misaligned <= 1e-8))
                {
                    return null;
                }

                double h = new Vector3D(screw.O, pl.Origin).Dot(n) / n.Dot(screw.A);
                round = new Round(element, [], pl, null, h, 0, 0, 0, 0, 0, misaligned);
                break;
            }
            case SurfaceKind.Cone:
            {
                Cone3D co = s.Cone();
                var dir = new Vector3D(co.Axis.Direction);
                var off = new Vector3D(screw.O, co.Origin);
                double height = off.Dot(screw.A), apart = (off - screw.A * height).Magnitude, sine = Math.Sin(co.SemiAngle.Radians);
                double reach = Math.Abs(co.ReferenceRadius) + Math.Max(Math.Abs(element.V0), Math.Abs(element.V1));
                double misaligned = apart + dir.Cross(screw.A).Magnitude * reach;
                if (!(misaligned <= 1e-8) || Math.Abs(sine) < 1e-6)
                {
                    return null;
                }

                double sigma = dir.Dot(screw.A) >= 0 ? 1 : -1;
                round = new Round(element, [], null, co, height, co.ReferenceRadius, sine, sigma * Math.Cos(co.SemiAngle.Radians), element.V0, element.V1, misaligned);
                break;
            }
            default:
                return null;
        }

        foreach (Edge e in face.SubShapes<Edge>())
        {
            if (Tool.Degenerated(e))
            {
                continue;
            }

            if (EdgeStrip(e, screw) is not { } strip)
            {
                return null;
            }

            round.Edges.Add((strip, EdgeGaps.Band(e, face)));
        }

        return round;
    }

    // A bound below a round face's distance from a strip (decision 2750, as its review amended): its edges' against the
    // strip turned through every angle, where the whole strip is proved not to meet the face; nothing where it may. Null
    // where a strips' search ran out
    private static double? RoundFloor(Round round, Strip strip, in Screw screw, double limit)
    {
        Strip whole = strip.Whole();
        double lower = double.PositiveInfinity, apart = 1e-9 + 4 * round.Misaligned;
        bool meets = false;
        foreach (var (edge, band) in round.Edges)
        {
            // An edge within its own deviation, a hair and four times the face's misalignment of the whole strip may touch it,
            // as the arc is worked out on the coaxial face, not the face's own. Why four is enough (twice would do): where
            // the strip's arc on the face's own surface has an end inside the face but the coaxial arc's end, classified
            // in its stead (ArcEnters), is outside it, an edge lies within twice the misalignment of the strip. Both ends
            // are where one profile end's helix (radius r, rising c a radian) meets the surface. Along that helix between
            // them, its height over the face's own plane (which meets the axis at H, as the coaxial one does) is
            // f(θ) = c (θ − θ_coaxial) + r tan α cos(θ − φ), α the tilt: nothing at the face's end, so
            // |c (θ_face − θ_coaxial)| ≤ r tan α, and |f| ≤ 2 r tan α between. The helix's points dropped onto the plane,
            // each |f| cos α ≤ 2 r sin α from its own, make a path in it from outside the face to inside, which crosses an
            // edge within 2 r sin α ≤ 2 'misaligned' of the strip (r, the inside end's radius, is no more than 'most'). A cone
            // is the same: the helix's signed distance from the coaxial cone is linear in its height, and from the face's
            // own within its misalignment of that, so between the two ends it is within twice it. An arc that enters
            // across an edge meets it, within the edge's deviation. Measured, the path's furthest from the helix is 1.87
            // times the misalignment (200,000 random tilts, radii and rises). The face itself is bounded by its pcurves,
            // which is where ArcEnters classifies, and an arc that enters across its boundary crosses the pcurves' points,
            // which lie within the edge's band (its tolerance, or the gap proved less, decision 2949) of its curve: so the
            // band is added too, both to what may touch and to what the edges bound (the review of K-30 found the arc
            // crossing a sliver of a sector whose edges' curves were its pcurves turned by ε, the bound 5.3e-6 for 0).
            // A coaxial circle's band of heights is exact here: against a whole strip a point's distance depends only on
            // its height less rise
            if (Helicoids.Nearest(edge, whole, screw.C, limit + edge.Deviation + whole.Deviation) is not var (low, _, _, _, _))
            {
                return null;
            }

            meets |= low <= edge.Deviation + apart + band;
            double bound = low - edge.Deviation - whole.Deviation - band;
            lower = Math.Min(lower, bound);
        }

        if (meets || ArcEnters(round, whole, screw))
        {
            return 0;
        }

        return Math.Max(0, lower);
    }

    // Whether the whole strip's arc on the face's surface may start inside the face: the arc's ends, where its profile's ends
    // reach the plane's height, or where the cone's radius is reached within the face's box of v, classified on the face
    private static bool ArcEnters(Round round, Strip whole, in Screw screw)
    {
        var ends = new List<(double R, double Zeta, double Z)>();
        if (round.Plane is not null)
        {
            ends.Add((whole.R0, whole.Z0, round.H));
            ends.Add((whole.R1, whole.Z1, round.H));
        }
        else
        {
            // v at which the cone's radius is the profile's r(s), linear in s; the s where it is in [V0, V1]
            double V(double s) => (whole.R0 + s * (whole.R1 - whole.R0) - round.R0) / round.Sine;
            double va = V(0), vb = V(1);
            double lo = 0, hi = 1;
            if (va != vb)
            {
                double s0 = (round.V0 - va) / (vb - va), s1 = (round.V1 - va) / (vb - va);
                (lo, hi) = (Math.Max(0, Math.Min(s0, s1)), Math.Min(1, Math.Max(s0, s1)));
            }
            else if (va < round.V0 || va > round.V1)
            {
                return false;
            }

            if (lo > hi)
            {
                return false;
            }

            foreach (double s in new[] { lo, hi })
            {
                double v = V(s);
                ends.Add((whole.R0 + s * (whole.R1 - whole.R0), whole.Z0 + s * (whole.Z1 - whole.Z0), round.H + v * round.Rise));
            }
        }

        foreach (var (r, zeta, z) in ends)
        {
            double theta = (z - zeta) / screw.C;
            Point3D p = screw.At(r, theta, zeta);
            double u, v;
            if (round.Plane is { } pl)
            {
                global::Kerf.Engine.Geometry.ElSLib.Parameters(pl, p, out u, out v);
            }
            else
            {
                global::Kerf.Engine.Geometry.ElSLib.Parameters(round.Cone!.Value, p, out u, out v);
            }

            Containment state = round.Element.Classify(round.Plane is null ? Period(u, round.Element.U0) : u, v);
            if (state != Containment.Out)
            {
                return true;
            }
        }

        return false;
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
