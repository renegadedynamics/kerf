// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Healing;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

/// <summary>
/// The rolling-ball chamfer (<see cref="ChamferMode.RollingBall"/>; lane SC2, decision 3598): the face through the
/// contacts of a ball of the given radius rolled along the edge between its faces, the chord of the fillet of that radius.
/// Where every section of an edge is the same (a straight edge between planes, or between a plane and a cylinder along it, or two;
/// a circle or arc between surfaces turned about its axis, straight in section), the ball's contacts are found in closed form and
/// the chamfer is the one by those distances, with all its checks. Elsewhere it is Kerf's own fillet of that radius with each of
/// its faces' sections replaced by their chords: the segment between each arc and its chord added back, the fillet's surface and
/// the ruled surface through its two contact lines bounding it, held to the volume of that segment integrated over the fillet's
/// parameters and to the area the new faces give.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>The rolling-ball chamfer's edges as chamfers by the distances to the ball's contacts, where every edge's section is the
    /// same along it; null where one isn't. <paramref name="offFace"/> where an edge's section is the same along it but no ball of the
    /// radius touches both its faces on them (a contact past a face's end), which the fillet can't build either.</summary>
    public static EdgeChamfer[]? BallDistances(Shape shape, EdgeChamfer[] specs, out Diagnostic? offFace) =>
        BallDistances(shape, specs, out offFace, out _);

    /// <summary>As <see cref="BallDistances(Shape, EdgeChamfer[], out Diagnostic?)"/>, with the chords of the edges whose ball rolls on
    /// past a flat onto a round (decision 3605), for the result to be checked against.</summary>
    public static EdgeChamfer[]? BallDistances(Shape shape, EdgeChamfer[] specs, out Diagnostic? offFace, out List<RolledChord> rolled)
    {
        offFace = null;
        rolled = [];
        if (shape.AllSolids().Length != 1)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var converted = new EdgeChamfer[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            EdgeChamfer? one;
            try
            {
                one = BallDistances(shape, neighbours, specs[i], rolled, out string? off, out double? fits);
                if (off is not null)
                {
                    offFace = Diagnostic.Error(FilletDiagnostics.TooLarge,
                        $"The rolling-ball chamfer with a radius of {specs[i].Distance.ToString("G6", CultureInfo.InvariantCulture)} on {Edges([specs[i].Edge])} "
                        + $"couldn't be built: {off}"
                        + (fits is { } most ? $"; the most that fits is a ball of radius {most.ToString("G9", CultureInfo.InvariantCulture)}." : "."))
                        .WithShapes([specs[i].Edge]);
                    if (fits is { } limit)
                    {
                        offFace = offFace.WithValue(DiagnosticValue.Limit, limit);
                    }
                    return null;
                }
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
            {
                return null;
            }
            if (one is not { } c)
            {
                return null;
            }
            converted[i] = c;
        }
        return converted;
    }

    private static EdgeChamfer? BallDistances(Shape shape, Neighbours neighbours, in EdgeChamfer spec, List<RolledChord> rolled, out string? off, out double? fits)
    {
        off = null;
        fits = null;
        double r = spec.Distance;

        // Between two lines in section (planes; a plane, cylinder or cone about a circle): the ball's contacts are r cot(α / 2) from
        // the edge along both, α the angle the faces make, as a fillet's are
        if ((Read(neighbours, spec.Edge) ?? ReadRim(neighbours, spec.Edge) ?? ReadRim(neighbours, spec.Edge, arc: true)) is { } corner)
        {
            double on = r * corner.ContactPerRadius;

            // Unless a contact runs past its flat's end onto a round tangent to it: the ball rolled on there, or refused, saying why
            // (decision 3605). The chamfer by these distances would put that contact on the chain at the distance as a
            // chord (decision 3199), which isn't where the ball touches it
            IReadOnlyList<Face> beside = neighbours.Faces(spec.Edge);
            if (beside.Count == 2 && !beside[0].IsSame(beside[1]))
            {
                if (BallOntoRound(shape, neighbours, spec.Edge, beside[0], beside[1], r, on, corner.ContactPerRadius, corner.IsConvex, out off, out fits) is { } onto)
                {
                    rolled.Add(onto.Chord);
                    return onto.Spec;
                }
                if (off is not null)
                {
                    return null;
                }
            }
            return EdgeChamfer.Distances(spec.Edge, on, on, corner.One.Face);
        }
        return StraightBall(neighbours, spec.Edge, r, out off);
    }

    /// <summary>A face beside a straight edge, in its section: a line (Normal its outward normal) or a circle (Centre and Radius, and
    /// whether the face's outward normal points away from the centre).</summary>
    private readonly record struct BallSide(Face Face, bool IsCircle, (double X, double Y) Normal, (double X, double Y) Centre, double Radius, bool Away);

    // A straight edge between a plane and a cylinder along it, or two: the ball's centre is r from both, on the material's side of both
    // (or the air's, at a concave edge), found as the crossing of the two offsets in the section through the edge's middle
    private static EdgeChamfer? StraightBall(Neighbours neighbours, Edge edge, double r, out string? off)
    {
        off = null;
        if (Tool.Degenerated(edge))
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (curve.GetType() != CurveKind.Line || faces.Count != 2 || faces[0].IsSame(faces[1]))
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
        Vector3D u = Math.Abs(along.X) < 0.9 ? along.Cross(new Vector3D(1, 0, 0)) : along.Cross(new Vector3D(0, 1, 0));
        u *= 1 / u.Magnitude;
        Vector3D v = along.Cross(u);
        (double X, double Y) Flat(Point3D p)
        {
            Vector3D w = new(middle, p);
            return (w.Dot(u), w.Dot(v));
        }
        Point3D Lift((double X, double Y) p) => middle.Translated(u * p.X + v * p.Y);

        var sides = new BallSide[2];
        for (int i = 0; i < 2; i++)
        {
            if (ReadBallSide(neighbours, faces[i], along, middle, Flat) is not { } side)
            {
                return null;
            }
            sides[i] = side;
        }
        if (!sides[0].IsCircle && !sides[1].IsCircle)
        {
            return null;
        }

        // The ball's centre either side: in the material at a convex edge, in the air at a concave one; the right one has its contacts
        // on both faces, and is the nearest to the edge
        (double D1, double D2, double Distance)? best = null;
        (string Why, double Distance)? offBest = null;
        (double X, double Y)?[] into = [Into(sides[0], Lift), Into(sides[1], Lift)];
        foreach (double side in new[] { 1.0, -1.0 })
        {
            foreach ((double X, double Y) centre in Centres(sides[0], sides[1], r, side))
            {
                (double X, double Y) f1 = Foot(sides[0], centre, r), f2 = Foot(sides[1], centre, r);
                double d1 = Math.Sqrt(f1.X * f1.X + f1.Y * f1.Y), d2 = Math.Sqrt(f2.X * f2.X + f2.Y * f2.Y);
                if (d1 <= Tolerance || d2 <= Tolerance)
                {
                    continue;
                }
                double reach = Math.Sqrt(centre.X * centre.X + centre.Y * centre.Y);
                bool on1 = OnFace(sides[0].Face, Lift(f1)), on2 = OnFace(sides[1].Face, Lift(f2));
                if ((!on1 || !on2) && Leaves(f1, into[0]) && Leaves(f2, into[1]))
                {
                    BallSide offSide = on1 ? sides[1] : sides[0];
                    double at = on1 ? d2 : d1;
                    string why = $"the ball touches the {(offSide.IsCircle ? "cylindrical" : "flat")} face beside the edge {at.ToString("G6", CultureInfo.InvariantCulture)} "
                                 + "from it, past that face's end, so it doesn't roll between these two faces";
                    if (offBest is null || reach < offBest.Value.Distance)
                    {
                        offBest = (why, reach);
                    }
                }
                if (!on1 || !on2)
                {
                    continue;
                }
                if (best is null || reach < best.Value.Distance)
                {
                    best = (d1, d2, reach);
                }
            }
        }
        if (best is null && offBest is { } gone)
        {
            off = gone.Why;
        }
        return best is { } found ? EdgeChamfer.Distances(edge, found.D1, found.D2, faces[0]) : null;
    }

    // The way a side runs from the edge in section, its tangent there pointing into the face; null where neither way is on it
    private static (double X, double Y)? Into(in BallSide side, Func<(double X, double Y), Point3D> lift)
    {
        (double X, double Y) t = side.IsCircle ? (side.Centre.Y, -side.Centre.X) : (-side.Normal.Y, side.Normal.X);
        double size = Math.Sqrt(t.X * t.X + t.Y * t.Y);
        if (size <= 0)
        {
            return null;
        }
        t = (t.X / size, t.Y / size);
        const double step = 1e-4;
        return OnFace(side.Face, lift((t.X * step, t.Y * step))) ? t : OnFace(side.Face, lift((-t.X * step, -t.Y * step))) ? (-t.X, -t.Y) : null;
    }

    // Whether a contact lies the way its face runs from the edge (where that's known)
    private static bool Leaves((double X, double Y) foot, (double X, double Y)? into) =>
        into is not { } t || foot.X * t.X + foot.Y * t.Y > 0;

    private static BallSide? ReadBallSide(Neighbours neighbours, Face face, Vector3D along, Point3D middle, Func<Point3D, (double X, double Y)> flat)
    {
        if (neighbours.Normal(face) is { } normal)
        {
            Vector3D n = new(normal);
            if (Math.Abs(n.Dot(along)) > 1e-9)
            {
                return null;
            }
            (double X, double Y) tip = flat(middle.Translated(n));
            return new BallSide(face, false, tip, default, 0, false);
        }
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Cylinder)
        {
            return null;
        }
        Cylinder3D cylinder = surface.Cylinder();
        Vector3D axis = new(cylinder.Axis.Direction);
        if (Math.Abs(Math.Abs(axis.Dot(along)) - 1) > 1e-9)
        {
            return null;
        }
        Vector3D offAxis = new(cylinder.Axis.Origin, middle);
        offAxis -= axis * offAxis.Dot(axis);
        if (Math.Abs(offAxis.Magnitude - cylinder.Radius) > Tolerance)
        {
            return null;
        }
        Point3D centre = middle.Translated(offAxis * -1);
        bool away = cylinder.CoordinateSystem.IsRightHanded != (face.Orientation == Orientation.Reversed);
        return new BallSide(face, true, default, flat(centre), cylinder.Radius, away);
    }

    // The ball's centres r from both sides, on the material's side of both (side 1) or the air's (side -1)
    private static IEnumerable<(double X, double Y)> Centres(BallSide a, BallSide b, double r, double side)
    {
        if (!a.IsCircle)
        {
            return LineCircle(a, b, r, side);
        }
        if (!b.IsCircle)
        {
            return LineCircle(b, a, r, side);
        }
        double ra = OffsetRadius(a, r, side), rb = OffsetRadius(b, r, side);
        return ra <= 0 || rb <= 0 ? [] : CircleCircle(a.Centre, ra, b.Centre, rb);
    }

    // A circle offset by r: inwards where the material is inside it (its outward normal away from the centre), outwards where it's
    // outside; the other way for the air's side
    private static double OffsetRadius(in BallSide circle, double r, double side) => circle.Radius + (circle.Away ? -r : r) * side;

    private static IEnumerable<(double X, double Y)> LineCircle(BallSide line, BallSide circle, double r, double side)
    {
        // The line's offset: n · p = -r side, n its outward normal (through the edge, the section's origin)
        (double X, double Y) n = line.Normal;
        double k = -r * side;
        double rho = OffsetRadius(circle, r, side);
        if (rho <= 0)
        {
            yield break;
        }
        (double X, double Y) t = (-n.Y, n.X);
        (double X, double Y) o = (circle.Centre.X - k * n.X, circle.Centre.Y - k * n.Y);
        double b = t.X * o.X + t.Y * o.Y, c = o.X * o.X + o.Y * o.Y - rho * rho;
        double disc = b * b - c;
        if (disc < 0)
        {
            yield break;
        }
        foreach (double s in new[] { b - Math.Sqrt(disc), b + Math.Sqrt(disc) })
        {
            yield return (k * n.X + s * t.X, k * n.Y + s * t.Y);
        }
    }

    private static IEnumerable<(double X, double Y)> CircleCircle((double X, double Y) c1, double r1, (double X, double Y) c2, double r2)
    {
        double dx = c2.X - c1.X, dy = c2.Y - c1.Y, d = Math.Sqrt(dx * dx + dy * dy);
        if (d <= Tolerance || d > r1 + r2 || d < Math.Abs(r1 - r2))
        {
            yield break;
        }
        double a = (r1 * r1 - r2 * r2 + d * d) / (2 * d), h = Math.Sqrt(Math.Max(0, r1 * r1 - a * a));
        (double X, double Y) m = (c1.X + a * dx / d, c1.Y + a * dy / d);
        yield return (m.X - h * dy / d, m.Y + h * dx / d);
        yield return (m.X + h * dy / d, m.Y - h * dx / d);
    }

    // Where the ball of centre c touches the side
    private static (double X, double Y) Foot(in BallSide side, (double X, double Y) c, double r)
    {
        if (!side.IsCircle)
        {
            double off = c.X * side.Normal.X + c.Y * side.Normal.Y;
            return (c.X - off * side.Normal.X, c.Y - off * side.Normal.Y);
        }
        double dx = c.X - side.Centre.X, dy = c.Y - side.Centre.Y, d = Math.Sqrt(dx * dx + dy * dy);
        return (side.Centre.X + dx * side.Radius / d, side.Centre.Y + dy * side.Radius / d);
    }

    // ---- edges whose section changes: the fillet's sections replaced by their chords ----

    private static readonly Kerf.Measurement.MassOptions BallPrecise = new() { Tolerance = 1e-10 };

    /// <summary>
    /// The rolling-ball chamfer on edges whose section changes along them, from the fillet of the same radius already built: each
    /// face the fillet made gets back the segment between its sections and their chords. The fillet's faces must each be bounded by
    /// two contact lines and two sections (its parameters' isolines; not a chain of edges or a corner), its contacts on their faces,
    /// and the result one valid solid whose volume and area are the fillet's and the segments' (integrated over the fillet's
    /// parameters, apart from the Boolean). Otherwise a failure saying which of those it isn't.
    /// </summary>
    public static EngineOutcome BallChords(Shape filleted, History filletHistory, EdgeChamfer[] specs, double modelSize)
    {
        var faces = new List<Face>();
        foreach (EdgeChamfer spec in specs)
        {
            IReadOnlyList<Shape> made = filletHistory.Generated(spec.Edge);
            if (made.Count == 0)
            {
                return BallRefused(specs, "the fillet of that radius made no face for an edge");
            }
            foreach (Shape f in made)
            {
                if (f.Type == ShapeKind.Face && !faces.Any(g => g.IsSame(ShapeCasts.Face(f))))
                {
                    faces.Add(ShapeCasts.Face(f));
                }
            }
        }
        var neighbours = new Neighbours(filleted);
        SolidClassifier? classifier = filleted.AllSolids().Length == 1 ? new SolidClassifier(filleted.AllSolids()[0]) : null;
        if (classifier is null)
        {
            return BallRefused(specs, "the fillet of that radius isn't one solid");
        }
        var removed = new List<Shape>();
        var added = new List<Shape>();
        double segmentVolume = 0, areaChange = 0;
        var chords = new List<Face>();
        foreach (Face face in faces)
        {
            ChamferMeet.LookAtLimit();
            if (Segment(neighbours, face, faces, modelSize, out string? why) is not { } segment)
            {
                return BallRefused(specs, why!);
            }
            // A convex edge's chord runs inside the fillet's round, so its segment is cut away; a concave one's outside, so it's added
            classifier.Perform(segment.Inside, Precision.Confusion());
            int sign = classifier.State() switch { Containment.In => -1, Containment.Out => 1, _ => 0 };
            if (sign == 0)
            {
                return BallRefused(specs, "the segment between a fillet face and its chords is neither inside the fillet nor outside it");
            }
            (sign < 0 ? removed : added).Add(segment.Solid);
            segmentVolume += sign * segment.Volume;
            areaChange += segment.ChordArea + sign * segment.CapsArea - Integral.AreaOfFaces(face);
            chords.Add(segment.Chord);
        }

        ChamferMeet.LookAtLimit();
        Shape? result = filleted;
        History? cut = null, fused = null;
        if (removed.Count > 0)
        {
            result = Boolean(new EngineCut(), filleted, removed, out cut, simplify: true);
        }
        if (result is not null && added.Count > 0)
        {
            result = Boolean(new EngineFuse(), result.Value, added, out fused, simplify: true);
        }
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return BallRefused(specs, "cutting the segments from the fillet, or adding them to it, didn't give one solid");
        }
        Shape solid = result.Value.AllSolids()[0];
        if (Validity.Problem(solid, "The chamfer") is { } invalid)
        {
            return BallRefused(specs, $"the result isn't valid: {invalid.Message}");
        }
        ChamferMeet.LookAtLimit();
        double before = Kerf.Measurement.MeasureOperations.IntegrateVolumeOrThrow(filleted, BallPrecise);
        double after = Kerf.Measurement.MeasureOperations.IntegrateVolumeOrThrow(solid, BallPrecise);
        double areaBefore = Kerf.Measurement.MeasureOperations.IntegrateAreaOrThrow(filleted, BallPrecise);
        double areaAfter = Kerf.Measurement.MeasureOperations.IntegrateAreaOrThrow(solid, BallPrecise);
        double volumeMiss = Math.Abs(after - before - segmentVolume), areaMiss = Math.Abs(areaAfter - areaBefore - areaChange);
        if (volumeMiss > 1e-6 * Math.Max(Math.Abs(segmentVolume), 1e-3 * after) || areaMiss > 1e-6 * Math.Max(areaAfter, 1))
        {
            return BallRefused(specs, $"its volume is {volumeMiss:G3} off the fillet's and the segments' between the arcs and chords ({segmentVolume:G9}), "
                                      + $"its area {areaMiss:G3}");
        }

        // The fillet's record, then the Boolean's; the chords' faces generated by the edges
        History history = new(filletHistory);
        if (cut is not null)
        {
            history.Merge(cut, keepsMakers: true);
        }
        if (fused is not null)
        {
            history.Merge(fused, keepsMakers: true);
        }
        foreach (EdgeChamfer spec in specs)
        {
            // Its own chords, one for each face its fillet made, and not every edge's (decision 77006)
            IReadOnlyList<Shape> made = filletHistory.Generated(spec.Edge);
            Face[] own = [.. chords.Where((_, i) => made.Any(m => m.IsSame(faces[i])))];
            foreach (Face face in solid.AllFaces())
            {
                if (own.Any(c => OnSameSurface(face, c)))
                {
                    history.AddGenerated(spec.Edge, face);
                }
            }
        }
        Shape built = solid;
        return new EngineOutcome(true, () => built, history, Valid: true);
    }

    private static EngineOutcome BallRefused(EdgeChamfer[] specs, string why)
    {
        Diagnostic refused = Diagnostic.Error(FilletDiagnostics.Failed,
            $"The rolling-ball chamfer with a radius of {specs.Max(static s => s.Distance):G6} on {Edges([.. specs.Select(static s => s.Edge)])} couldn't be built: {why}.")
            .WithShapes(specs.Select(static s => (Shape)s.Edge));
        return new EngineOutcome(false, static () => default, Failure: refused, MoreFailures: [refused]);
    }

    private static bool OnSameSurface(Face face, Face chord)
    {
        Surface? a = Tool.Surface(face), b = Tool.Surface(chord);
        return a is not null && ReferenceEquals(a, b);
    }

    /// <summary>One fillet face's segment: the solid between its surface and the chords' ruled surface, its volume integrated, and the
    /// chord's and caps' areas.</summary>
    private sealed record BallSegment(Shape Solid, double Volume, double ChordArea, double CapsArea, Face Chord, Point3D Inside);

    private static BallSegment? Segment(Neighbours neighbours, Face face, List<Face> filletFaces, double modelSize, out string? why)
    {
        why = null;
        if (Tool.Surface(face) is not { } surface)
        {
            why = "a face of the fillet has no surface";
            return null;
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);

        // Its edges: two contact lines, isolines of one parameter at its bounds, tangent to the faces beside them, and two sections,
        // isolines of the other, ending on faces they meet at an angle
        int contactsOnU = 0, contactsOnV = 0, endsOnU = 0, endsOnV = 0;
        var contacts = new List<(double At, Face Beside, double Tolerance)>();
        foreach (Edge edge in neighbours.Edges(face))
        {
            IReadOnlyList<Face> beside = neighbours.Faces(edge);
            if (beside.Any(f => !f.IsSame(face) && filletFaces.Any(g => g.IsSame(f))))
            {
                why = "the fillet's faces meet one another (a chain of edges or a corner), which isn't built yet";
                return null;
            }
            Face[] other = [.. beside.Where(f => !f.IsSame(face))];
            if (other.Length != 1 || Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } pcurve)
            {
                why = "an edge of the fillet's face isn't between it and one other face";
                return null;
            }
            Point2D a = pcurve.Value(first), b = pcurve.Value(0.5 * (first + last)), c = pcurve.Value(last);
            double du = Math.Max(u1 - u0, 1e-12), dv = Math.Max(v1 - v0, 1e-12);
            bool onU = Math.Abs(a.X - b.X) < 1e-9 * du && Math.Abs(a.X - c.X) < 1e-9 * du && (Math.Abs(a.X - u0) < 1e-9 * du || Math.Abs(a.X - u1) < 1e-9 * du);
            bool onV = Math.Abs(a.Y - b.Y) < 1e-9 * dv && Math.Abs(a.Y - c.Y) < 1e-9 * dv && (Math.Abs(a.Y - v0) < 1e-9 * dv || Math.Abs(a.Y - v1) < 1e-9 * dv);
            if (onU == onV)
            {
                why = "the fillet's face isn't bounded by its contact lines and its sections (its ends aren't square to its run)";
                return null;
            }
            bool tangent = Tangent(edge, face, b, other[0], 0.5 * (first + last));
            if (tangent)
            {
                contactsOnU += onU ? 1 : 0;
                contactsOnV += onV ? 1 : 0;
                contacts.Add((onU ? a.X : a.Y, other[0], Tool.Tolerance(edge)));
            }
            else
            {
                endsOnU += onU ? 1 : 0;
                endsOnV += onV ? 1 : 0;
            }
        }
        bool sectionIsU;
        if (contactsOnU == 2 && endsOnV == 2 && contactsOnV == 0 && endsOnU == 0)
        {
            sectionIsU = true;
        }
        else if (contactsOnV == 2 && endsOnU == 2 && contactsOnU == 0 && endsOnV == 0)
        {
            sectionIsU = false;
        }
        else
        {
            why = "the fillet's face isn't four-sided, two contact lines and two sections";
            return null;
        }
        (double s0, double s1, double t0, double t1) = sectionIsU ? (u0, u1, v0, v1) : (v0, v1, u0, u1);
        Point3D At(double s, double t) => sectionIsU ? surface.Value(s, t) : surface.Value(t, s);

        // Its contacts on the faces beside it: the fillet's contact lines, measured against the faces' own surfaces at 17 points, within
        // the precision ChFi3d gave the edge and a millionth of the model's size
        foreach ((double at, Face beside, double tolerance) in contacts)
        {
            if (Tool.Surface(beside) is not { } besideSurface)
            {
                why = "a face beside the fillet has no surface";
                return null;
            }
            double allowed = Math.Min(Math.Max(tolerance, 1e-7), Math.Max(1e-6, 1e-6 * modelSize));
            for (int i = 0; i <= 16; i++)
            {
                Point3D p = At(at, t0 + (t1 - t0) * i / 16);
                var project = new ProjectPointOnSurface(p, besideSurface);
                double gap = project.IsDone ? project.LowerDistance() : double.PositiveInfinity;
                if (gap > allowed)
                {
                    why = $"a contact of the fillet lies {gap:G3} off its face, more than {allowed:G3}";
                    return null;
                }
            }
        }

        // The chord's surface: ruled through the two contact lines, paired by the run's parameter, the sections' own
        Curve3D contact0 = sectionIsU ? surface.UIsoCurve(s0) : surface.VIsoCurve(s0);
        Curve3D contact1 = sectionIsU ? surface.UIsoCurve(s1) : surface.VIsoCurve(s1);
        Face chord = Fill.Face(new MakeEdge(contact0, t0, t1).Edge(), new MakeEdge(contact1, t0, t1).Edge());

        // The fillet's own face over the whole of its parameters, and each end's cap, the section's arc and its chord, flat
        Face round = new MakeFace(surface, u0, u1, v0, v1, Tolerance).Face();
        var sewing = new Sewing(Math.Max(1e-6, 1e-8 * modelSize));
        sewing.Add(chord);
        sewing.Add(round);
        double capsArea = 0;
        foreach (double t in new[] { t0, t1 })
        {
            Curve3D section = sectionIsU ? surface.VIsoCurve(t) : surface.UIsoCurve(t);
            Point3D p0 = At(s0, t), p1 = At(s1, t), pm = At(0.5 * (s0 + s1), t);
            var plane = new Plane3D(p0, new Direction3D(new Vector3D(p0, p1).Cross(new Vector3D(p0, pm))));
            for (int i = 1; i < 16; i++)
            {
                if (plane.DistanceTo(At(s0 + (s1 - s0) * i / 16, t)) > Math.Max(1e-7, 1e-9 * modelSize))
                {
                    why = "a section of the fillet at an end isn't flat";
                    return null;
                }
            }
            var wire = new MakeWire();
            wire.Add(new MakeEdge(section, s0, s1).Edge());
            wire.Add(new MakeEdge(p1, p0).Edge());
            Face cap = new MakeFace(plane, wire.Wire()).Face();
            capsArea += Integral.AreaOfFaces(cap);
            sewing.Add(cap);
        }
        sewing.Perform();
        Shape sewn = sewing.SewedShape();
        var shells = sewn.AllShells();
        if (shells.Length != 1 || sewing.FreeEdgeCount != 0)
        {
            why = "the segment between a fillet face and its chords didn't close";
            return null;
        }
        Solid solid = BrepLibrary.ClosedSolidOriented(new MakeSolid(shells[0]).Solid(), out bool oriented);
        if (!oriented)
        {
            why = "the segment between a fillet face and its chords couldn't be oriented";
            return null;
        }
        Face sewnChord = sewing.IsModified(chord) ? ShapeCasts.Face(sewing.Modified(chord)) : chord;
        double sm = 0.5 * (s0 + s1), tm = 0.5 * (t0 + t1);
        Point3D arcMiddle = At(sm, tm), chordMiddle = At(s0, tm).Translated(new Vector3D(At(s0, tm), At(s1, tm)) * 0.5);
        Point3D inside = arcMiddle.Translated(new Vector3D(arcMiddle, chordMiddle) * 0.5);
        return new BallSegment(solid, SegmentVolume(surface, sectionIsU, s0, s1, t0, t1), Integral.AreaOfFaces(chord), capsArea, sewnChord, inside);
    }

    // Whether the fillet's face meets the other along the edge without a crease: a contact line, where a section's end meets its end face
    // at an angle. Their normals at the edge's middle, from each face's own curve of it
    private static bool Tangent(Edge edge, Face face, Point2D onFace, Face other, double at)
    {
        Surface surface = Tool.Surface(face)!;
        surface.D1(onFace.X, onFace.Y, out _, out Vector3D du, out Vector3D dv);
        if (Tool.CurveOnSurface(edge, other, out double first, out double last) is not { } pcurve || Tool.Surface(other) is not { } beside)
        {
            return false;
        }
        Point2D q = pcurve.Value(Math.Clamp(at, Math.Min(first, last), Math.Max(first, last)));
        beside.D1(q.X, q.Y, out _, out Vector3D eu, out Vector3D ev);
        Vector3D n1 = du.Cross(dv), n2 = eu.Cross(ev);
        double sine = n1.Cross(n2).Magnitude / Math.Max(n1.Magnitude * n2.Magnitude, 1e-300);
        return sine < 1e-3;
    }

    // The segment's volume: P(s, t, w) = (1 - w) F(s, t) + w C(s, t), C the chord's point paired with F's (λ = (s - s0) / (s1 - s0)
    // of the way from F(s0, t) to F(s1, t)), integrated by Gauss–Legendre over its parameters; exact in w (the Jacobian is quadratic
    // there), and to the panels' order in s and t
    private static double SegmentVolume(Surface surface, bool sectionIsU, double s0, double s1, double t0, double t1)
    {
        void D1(double s, double t, out Point3D p, out Vector3D ds, out Vector3D dt)
        {
            if (sectionIsU)
            {
                surface.D1(s, t, out p, out ds, out dt);
            }
            else
            {
                surface.D1(t, s, out p, out dt, out ds);
            }
        }
        double[] x5 = [-0.9061798459386640, -0.5384693101056831, 0, 0.5384693101056831, 0.9061798459386640];
        double[] w5 = [0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891];
        double[] x3 = [-0.7745966692414834, 0, 0.7745966692414834];
        double[] w3 = [0.5555555555555556, 0.8888888888888888, 0.5555555555555556];
        const int sPanels = 8, tPanels = 64;
        double hs = (s1 - s0) / sPanels, ht = (t1 - t0) / tPanels, total = 0;
        for (int it = 0; it < tPanels; it++)
        {
            ChamferMeet.LookAtLimit();
            for (int jt = 0; jt < 5; jt++)
            {
                double t = t0 + ht * (it + 0.5 + 0.5 * x5[jt]);
                D1(s0, t, out Point3D a, out _, out Vector3D at);
                D1(s1, t, out Point3D b, out _, out Vector3D bt);
                Vector3D cs = new Vector3D(a, b) * (1 / (s1 - s0));
                for (int iS = 0; iS < sPanels; iS++)
                {
                    for (int jS = 0; jS < 5; jS++)
                    {
                        double s = s0 + hs * (iS + 0.5 + 0.5 * x5[jS]);
                        double lambda = (s - s0) / (s1 - s0);
                        D1(s, t, out Point3D f, out Vector3D fs, out Vector3D ft);
                        Point3D c = a.Translated(new Vector3D(a, b) * lambda);
                        Vector3D ct = at * (1 - lambda) + bt * lambda;
                        Vector3D pw = new(f, c);
                        double inner = 0;
                        for (int jw = 0; jw < 3; jw++)
                        {
                            double w = 0.5 + 0.5 * x3[jw];
                            Vector3D ps = fs * (1 - w) + cs * w, pt = ft * (1 - w) + ct * w;
                            inner += w3[jw] * 0.5 * Math.Abs(ps.Cross(pt).Dot(pw));
                        }
                        total += w5[jt] * 0.5 * ht * w5[jS] * 0.5 * hs * inner;
                    }
                }
            }
        }
        return total;
    }
}
