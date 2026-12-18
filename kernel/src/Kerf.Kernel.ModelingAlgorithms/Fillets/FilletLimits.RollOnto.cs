// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// A chamfer whose contact runs past a flat face's end onto a convex round tangent to it, on a straight edge between two planes
// (lane SCP; decisions 93501 and 93502, placeholders). Both are found in closed form in the section square to the edge and built
// as the chamfer by two distances, which ChFi3d measures as chords (decision 3199), so it puts the contacts exactly where they
// were found:
// - a chamfer by a distance and an angle: the contact at the chord distance on the round, the chamfer's face through it at the
//   angle from the reference face's own plane (the owner's ruling; it was refused, decision 3200);
// - a rolling-ball chamfer (decision 90703): the ball rolled on from the flat onto the round, its contacts its feet there, as
//   Parasolid-family modellers and SolidCore measure it (the owner's ruling of 15 December 2026); it was the chord chamfer of the
//   ball's distances on the flat, silent.
// Each is checked after it's built: the chord between the contacts must be the result's face, at three sections along the edge.
internal static partial class FilletLimits
{
    /// <summary>
    /// A flat face beside a straight edge that runs on, past a straight far edge parallel to the edge, onto a convex round along it,
    /// tangent. In the section square to the edge through its middle: the origin the edge, X into the flat, Y its outward normal;
    /// the flat is Y = 0 for 0 ≤ X ≤ Width, the round's centre (Width, −Radius).
    /// </summary>
    internal readonly record struct FlatThenRound(Face Flat, Face Round, Point3D Middle, Vector3D Along, double Length, Vector3D Into, Vector3D Out,
                                                  double Width, double Radius)
    {
        public Point3D Lift((double X, double Y) p, double along = 0) => Middle.Translated(Into * p.X + Out * p.Y + Along * along);

        public (double X, double Y) Flat2(Vector3D v) => (v.Dot(Into), v.Dot(Out));

        // The point on the round at the angle φ past the flat's end
        public (double X, double Y) OnRound(double phi) => (Width + Radius * Math.Sin(phi), -Radius + Radius * Math.Cos(phi));

        // Where the round's angle stops growing the distance from the edge: w cos φ + R sin φ = 0
        public double FarthestAngle => Math.PI - Math.Atan2(Width, Radius);

        /// <summary>The point of the face chain at the straight-line distance <paramref name="d"/> from the edge, past the flat: its
        /// angle on the round, by halving the distance's square, w² + 2wR sin φ + 2R²(1 − cos φ), which grows up to
        /// <see cref="FarthestAngle"/>; null where the chain is never that far.</summary>
        public double? ChordAngle(double d)
        {
            double w = Width, r = Radius;
            double Squared(double phi) => w * w + 2 * w * r * Math.Sin(phi) + 2 * r * r * (1 - Math.Cos(phi));
            double lo = 0, hi = FarthestAngle;
            if (d <= Width || d * d > Squared(hi))
            {
                return null;
            }
            for (int i = 0; i < 200 && hi - lo > 1e-17; i++)
            {
                double mid = (lo + hi) / 2;
                if (Squared(mid) < d * d)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            return (lo + hi) / 2;
        }
    }

    /// <summary>A chamfer whose contacts were found here, to be checked on the result: the contacts in the section through the edge's
    /// middle, and the way out of the part, square to their chord.</summary>
    internal readonly record struct RolledChord(Edge Edge, Point3D First, Point3D Second, Vector3D Along, double Length, Vector3D Out);

    /// <summary>
    /// The flat <paramref name="flat"/> beside the straight <paramref name="edge"/> read as a flat then a round, where it ends along
    /// the whole edge at a straight edge parallel to it, across which a convex cylinder along the edge is tangent to it, and nothing
    /// of the flat's boundary lies between; null otherwise.
    /// </summary>
    // reaching: where given, only a flat narrower than this (by more than the tolerance) is read further: a contact within the flat
    // needs nothing of it, so the probes and the tangent-face test below aren't paid for (review of SCP items 1 and 4, its point 3)
    internal static FlatThenRound? ReadFlatThenRound(Shape shape, Neighbours neighbours, Edge edge, Face flat, double? reaching = null)
    {
        if (Tool.Degenerated(edge) || neighbours.Normal(flat) is not { } normal)
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        if (curve.GetType() != CurveKind.Line)
        {
            return null;
        }
        Point3D start = curve.Value(curve.FirstParameter()), end = curve.Value(curve.LastParameter());
        double length = start.DistanceTo(end);
        if (length <= Tolerance)
        {
            return null;
        }
        Vector3D along = new Vector3D(start, end) * (1 / length);
        Point3D middle = start.Translated(along * (length / 2));
        Vector3D outward = new(normal);
        if (Math.Abs(outward.Dot(along)) > 1e-9)
        {
            return null;
        }
        Vector3D across = outward.Cross(along);
        across *= 1 / across.Magnitude;
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(flat));
        FlatThenRound? found = null;
        foreach (Edge boundary in neighbours.Edges(flat))
        {
            if (boundary.IsSame(edge) || Tool.Degenerated(boundary))
            {
                continue;
            }
            var b = new EdgeCurveAdaptor(boundary);
            if (b.GetType() != CurveKind.Line || Math.Abs(Math.Abs(new Vector3D(b.Line().Direction).Dot(along)) - 1) > 1e-9)
            {
                continue;
            }
            Vector3D w0 = new(middle, b.Value(b.FirstParameter())), w1 = new(middle, b.Value(b.LastParameter()));
            // The flat lies between the edge and its far edge, so the way in is the far edge's side
            Vector3D into = w0.Dot(across) >= 0 ? across : across * -1;
            double width = w0.Dot(into);
            double s0 = w0.Dot(along), s1 = w1.Dot(along);
            if (width <= 10 * tolerance || Math.Abs(w1.Dot(into) - width) > tolerance
                || Math.Min(s0, s1) > -length / 2 + tolerance || Math.Max(s0, s1) < length / 2 - tolerance)
            {
                continue;
            }
            Face[] beyond = [.. neighbours.Faces(boundary).Where(f => !f.IsSame(flat))];
            if (beyond.Length != 1)
            {
                continue;
            }
            var surface = new FaceSurfaceAdaptor(beyond[0]);
            if (surface.GetType() != SurfaceKind.Cylinder)
            {
                continue;
            }
            Cylinder3D cylinder = surface.Cylinder();
            Vector3D axis = new(cylinder.Axis.Direction);
            if (Math.Abs(Math.Abs(axis.Dot(along)) - 1) > 1e-9)
            {
                continue;
            }
            // Convex (its outward normal away from its axis) and tangent to the flat at its far edge: its centre under that edge, the
            // radius in
            bool away = cylinder.CoordinateSystem.IsRightHanded != (beyond[0].Orientation == Orientation.Reversed);
            Vector3D toAxis = new(middle, cylinder.Axis.Origin);
            double cx = toAxis.Dot(into), cy = toAxis.Dot(outward), radius = cylinder.Radius;
            if (!away || Math.Abs(cx - width) > tolerance || Math.Abs(cy + radius) > tolerance)
            {
                continue;
            }
            if (found is null || width < found.Value.Width)
            {
                found = new FlatThenRound(flat, beyond[0], middle, along, length, into, outward, width, radius);
            }
        }
        if (found is not { } read || reaching is { } on && on <= read.Width + tolerance || !Inside(flat, middle.Translated(read.Into * (10 * tolerance)), tolerance))
        {
            return null;
        }

        // The flat on the far edge's side, and nothing of its boundary between the edge and the far edge: the flat holds the way in
        // at five places along the edge and four depths, and no edge of it with a tangent face across comes nearer (decision 3200's exact test)
        for (int i = 0; i <= 4; i++)
        {
            double at = (i / 4.0 - 0.5) * length * (1 - 1e-6);
            for (int k = 1; k <= 4; k++)
            {
                if (!Inside(flat, read.Lift((read.Width * (k == 4 ? 1 - 1e-6 : k / 4.0), 0), at), tolerance))
                {
                    return null;
                }
            }
        }
        Neighbours? asked = neighbours;
        if (OffFaceWidth(shape, edge, flat, read.Width * 1.5, ref asked) is not { Bound: false } exit || Math.Abs(exit.Width - read.Width) > tolerance)
        {
            return null;
        }
        return read;
    }

    /// <summary>
    /// A chamfer by a distance and an angle from a planar reference face whose contact at the distance runs past the face's end onto
    /// a convex round tangent to it, on a straight edge between two planes: the chamfer by two distances whose contacts are the chord
    /// contact on the round and the point the face through it, at the angle from the reference face's plane, meets the other face
    /// (decision 93501, placeholder). Null where the edge isn't that, or the face through the contact doesn't meet the other face.
    /// </summary>
    public static (EdgeChamfer Spec, RolledChord Chord)? AngleOntoRound(Shape shape, EdgeChamfer spec, Face reference)
    {
        if (spec.Angle?.Radians is not { } angle || reference.IsDefault)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        IReadOnlyList<Face> faces = neighbours.Faces(spec.Edge);
        if (faces.Count != 2 || faces[0].IsSame(faces[1]) || !(faces[0].IsSame(reference) || faces[1].IsSame(reference)))
        {
            return null;
        }
        Face other = faces[0].IsSame(reference) ? faces[1] : faces[0];
        // Only on a convex edge: on a concave one the chamfer adds material, and the angle's face onto the round isn't this
        // construction's; 3200's refusal stands there (the review of items 1 and 4, its point 2)
        if (Read(neighbours, spec.Edge) is not { IsConvex: true }
            || neighbours.Normal(other) is not { } otherNormal || ReadFlatThenRound(shape, neighbours, spec.Edge, reference) is not { } chain
            || chain.ChordAngle(spec.Distance) is not { } phi)
        {
            return null;
        }
        if (OtherSide(chain, other, otherNormal) is not { } side)
        {
            return null;
        }
        (double X, double Y) p = chain.OnRound(phi);

        // From the contact back towards the edge along the reference plane (−X), turned by the angle towards the other face's side
        (double X, double Y) s = side.Into;
        if (Math.Abs(s.Y) <= 1e-12)
        {
            return null;
        }
        (double X, double Y) way = (-Math.Cos(angle), Math.Sin(angle) * Math.Sign(s.Y));

        // p + λ way = μ s
        double det = way.X * -s.Y - way.Y * -s.X;
        if (Math.Abs(det) <= 1e-12)
        {
            return null;
        }
        double lambda = (-p.X * -s.Y - -p.Y * -s.X) / det;
        double mu = (way.X * -p.Y - way.Y * -p.X) / det;
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(other));
        if (lambda <= tolerance || mu <= tolerance)
        {
            return null;
        }
        (double X, double Y) q = (mu * s.X, mu * s.Y);
        if (!OnFace(chain.Round, chain.Lift(p)) || !OnFace(other, chain.Lift(q)))
        {
            return null;
        }
        return (EdgeChamfer.Distances(spec.Edge, spec.Distance, mu, reference), Chord(spec.Edge, chain, p, q));
    }

    /// <summary>
    /// A rolling-ball chamfer of radius <paramref name="r"/> on a straight edge between two planes whose contact on one, at
    /// <paramref name="on"/> from the edge, runs past its end onto a convex round tangent to it: the ball rolled on, its centre r from
    /// the other plane and r inside the round, its feet the contacts, as the chamfer by those chord distances (decision 93502,
    /// placeholder). Null where neither contact runs onto a round read so; <paramref name="off"/> says why where one does, or runs off
    /// onto a tangent face some other way, and no ball is built (the ball larger than the round, both sides rolling, a foot off its
    /// face), with the most that fits where it's known.
    /// </summary>
    // convex: whether the edge is; on a concave edge the ball isn't rolled on (the chamfer adds material there, and the ball would roll
    // onto the round's inside): a contact past a flat onto a tangent face is refused, saying so (the review of items 1 and 4, point 2)
    private static (EdgeChamfer Spec, RolledChord Chord)? BallOntoRound(Shape shape, Neighbours neighbours, Edge edge, Face first, Face second, double r, double on,
                                                                         double perRadius, bool convex, out string? off, out double? fits)
    {
        off = null;
        fits = null;
        Face[] both = [first, second];
        var chains = new FlatThenRound?[2];
        for (int i = 0; i < 2; i++)
        {
            if (neighbours.Normal(both[i]) is null)
            {
                continue;
            }
            double tolerance = Math.Max(Tolerance, Tool.Tolerance(both[i]));
            if (convex && ReadFlatThenRound(shape, neighbours, edge, both[i], on) is { } chain && on > chain.Width + tolerance)
            {
                chains[i] = chain;
                continue;
            }
            // Off onto a tangent face otherwise (a round about a circle, a concave round, a far edge at a slant): not followed here
            Neighbours? asked = neighbours;
            if (OffFaceWidth(shape, edge, both[i], on, ref asked) is { } exit && exit.Width < on - tolerance)
            {
                off = $"its contact {on.ToString("G6", CultureInfo.InvariantCulture)} from the edge runs past the end of a face beside it onto a face tangent to "
                      + (convex ? "it, which the ball isn't rolled onto on an edge like this one" : "it, which the ball isn't rolled onto on a concave edge");
                fits = exit.Bound ? null : exit.Width / perRadius;
                return null;
            }
        }
        if (chains[0] is null && chains[1] is null)
        {
            return null;
        }
        if (chains[0] is not null && chains[1] is not null)
        {
            off = "its contacts run past the ends of both faces beside it onto rounds tangent to them, which the ball isn't rolled onto together";
            // No limit: a ball rolling onto one round, its contact on the other flat, can be larger than either flat's (the review of
            // items 1 and 4, point 1: a bar's 1.5 builds where 1 was given as the most); what fits isn't known here
            return null;
        }
        FlatThenRound rolled = (chains[0] ?? chains[1])!.Value;
        Face other = chains[0] is null ? first : second;
        if (OtherSide(rolled, other, neighbours.Normal(other)!.Value) is not { } side)
        {
            return null;
        }

        // The ball's centre c = r m + λ s (m the other plane's inward normal), with |c − C| = R − r about the round's centre C
        double rho = rolled.Radius - r;
        if (rho <= 0)
        {
            off = $"past the flat {rolled.Width.ToString("G6", CultureInfo.InvariantCulture)} wide beside it the ball would roll onto a round of radius "
                  + $"{rolled.Radius.ToString("G6", CultureInfo.InvariantCulture)}, no larger than the ball, whose offset by it folds";
            // No limit: a ball smaller than the round rolls onto it, past the flat (the review of items 1 and 4, point 1: on a wall
            // 3.5 thick rounded 3, 1.7 builds where 0.5 was given as the most); what fits isn't known here
            return null;
        }
        (double X, double Y) s = side.Into, m = side.Inward, centre = (rolled.Width, -rolled.Radius);
        (double X, double Y) o = (r * m.X - centre.X, r * m.Y - centre.Y);
        double b = o.X * s.X + o.Y * s.Y, disc = b * b - (o.X * o.X + o.Y * o.Y - rho * rho);
        (double Lambda, (double X, double Y) Foot)? best = null;
        if (disc >= 0)
        {
            foreach (double lambda in new[] { -b - Math.Sqrt(disc), -b + Math.Sqrt(disc) })
            {
                (double X, double Y) c = (r * m.X + lambda * s.X, r * m.Y + lambda * s.Y);
                (double X, double Y) foot = (centre.X + (c.X - centre.X) * rolled.Radius / rho, centre.Y + (c.Y - centre.Y) * rolled.Radius / rho);
                if (lambda > Tolerance && foot.X - rolled.Width > 0 && (best is null || lambda < best.Value.Lambda))
                {
                    best = (lambda, foot);
                }
            }
        }
        if (best is not { } ball || !OnFace(rolled.Round, rolled.Lift(ball.Foot)) || !OnFace(other, rolled.Lift((ball.Lambda * s.X, ball.Lambda * s.Y))))
        {
            off = "rolled on past the flat beside it onto the round tangent to it, the ball doesn't touch that round and the other face on them";
            return null;
        }
        double chord = Math.Sqrt(ball.Foot.X * ball.Foot.X + ball.Foot.Y * ball.Foot.Y);
        return (EdgeChamfer.Distances(edge, chord, ball.Lambda, rolled.Flat), Chord(edge, rolled, ball.Foot, (ball.Lambda * s.X, ball.Lambda * s.Y)));
    }

    // The other plane beside the edge in the chain's section: its way in from the edge and its inward normal
    private static ((double X, double Y) Into, (double X, double Y) Inward)? OtherSide(in FlatThenRound chain, Face other, Direction3D normal)
    {
        Vector3D n = new(normal);
        if (Math.Abs(n.Dot(chain.Along)) > 1e-9)
        {
            return null;
        }
        Vector3D into = n.Cross(chain.Along);
        into *= 1 / into.Magnitude;
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(other));
        if (!Inside(other, chain.Middle.Translated(into * (10 * tolerance)), tolerance))
        {
            into = into * -1;
            if (!Inside(other, chain.Middle.Translated(into * (10 * tolerance)), tolerance))
            {
                return null;
            }
        }
        (double X, double Y) s = chain.Flat2(into), m = chain.Flat2(n * -1);
        return (s, m);
    }

    private static RolledChord Chord(Edge edge, in FlatThenRound chain, (double X, double Y) p, (double X, double Y) q)
    {
        // Out of the part, square to the chord: towards the edge, which the chamfer takes
        (double X, double Y) d = (q.X - p.X, q.Y - p.Y);
        (double X, double Y) n = (-d.Y, d.X);
        (double X, double Y) mid = ((p.X + q.X) / 2, (p.Y + q.Y) / 2);
        if (n.X * -mid.X + n.Y * -mid.Y < 0)
        {
            n = (-n.X, -n.Y);
        }
        double size = Math.Sqrt(n.X * n.X + n.Y * n.Y);
        Vector3D outward = chain.Into * (n.X / size) + chain.Out * (n.Y / size);
        return new RolledChord(edge, chain.Lift(p), chain.Lift(q), chain.Along, chain.Length, outward);
    }

    /// <summary>
    /// Where a chamfer's contacts were found here, whether the result holds them: at a quarter, half and three quarters along each
    /// edge, a point just outside the chord between them (away from the part) is outside the result and one just inside is inside,
    /// both at 1e-5 of the chord (at least 1e-6) from it. Null where it does; else the failure, naming the edge.
    /// </summary>
    public static Diagnostic? RolledChordsProblem(Shape made, IReadOnlyList<RolledChord> chords, string operation)
    {
        if (chords.Count == 0)
        {
            return null;
        }
        if (made.AllSolids() is not { Length: 1 } solids)
        {
            return Diagnostic.Error(FilletDiagnostics.Failed, $"{operation} isn't one solid, so where its contacts are can't be checked.");
        }
        // A classification the kernel can't confirm or decide (an expected failure: an unconfirmed measure, an undecided point, an unwatched fit) proves nothing: the check fails, loud, as an
        // unconfirmed measure is everywhere else (decision 2797's way; the full run's ExpectedFailureGuardTests found it escaping)
        try
        {
            return ChordsProblem(solids[0], chords, operation);
        }
        catch (Exception e) when (ExpectedFailures.Is(e))
        {
            return Diagnostic.Error(FilletDiagnostics.Failed,
                $"{operation} couldn't be checked against the contacts found for it: {ExpectedFailures.DiagnosticOf(e).Message}").WithShapes([.. chords.Select(static c => (Shape)c.Edge)]);
        }
    }

    private static Diagnostic? ChordsProblem(Shape solid, IReadOnlyList<RolledChord> chords, string operation)
    {
        var classifier = new SolidClassifier(solid);
        foreach (RolledChord chord in chords)
        {
            Cancellation.ThrowIfRequested();
            double size = chord.First.DistanceTo(chord.Second);
            double step = Math.Max(1e-6, 1e-5 * size);
            Point3D middle = new((chord.First.X + chord.Second.X) / 2, (chord.First.Y + chord.Second.Y) / 2, (chord.First.Z + chord.Second.Z) / 2);
            foreach (double k in new[] { -0.25, 0.0, 0.25 })
            {
                Point3D at = middle.Translated(chord.Along * (k * chord.Length));
                classifier.Perform(at.Translated(chord.Out * step), Tolerance);
                Containment outside = classifier.State();
                classifier.Perform(at.Translated(chord.Out * -step), Tolerance);
                Containment inside = classifier.State();
                if (outside != Containment.Out || inside != Containment.In)
                {
                    return Diagnostic.Error(FilletDiagnostics.Failed,
                        $"{operation} on {Edges([chord.Edge])} doesn't have its face through the contacts found for it, ({Say(chord.First)}) and "
                        + $"({Say(chord.Second)}) in the section through the edge's middle, so it isn't built.").WithShapes([chord.Edge]);
                }
            }
        }
        return null;

        static string Say(Point3D p) => string.Create(CultureInfo.InvariantCulture, $"{p.X:G6}, {p.Y:G6}, {p.Z:G6}");
    }
}
