// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether the edges a wall was made with, beside a solid with openings, are the thickness from the faces it keeps (decision
/// 87904). At an opening the engine cuts the moved faces in the order the solid's own meet; where the moved ones meet in another
/// order, the wall is thin in a strip beside their edges, or its rim runs on past the wall's end, which points across a face can miss.
/// </summary>
/// <remarks>
/// Inwards no point of the wall's far side is nearer than the thickness to a kept face whose wall reaches there, whichever the
/// join. Either way none is further: round joins put it the thickness from the nearest point of the solid, and mitred ones where
/// the faces moved and carried on meet, so no further than that from the surface, run on, of each face the nearest edge is of.
/// That holds where the walls are carried on to an opening too. The edges of the rim lie on the opening's surface, run on, so may
/// be nearer.
/// Inwards, an opening's round falls away from it, and the walls beneath go straight in (decision 75003), so none is measured to
/// it, and beside one only nearer is told. Outwards nearer isn't told: a wall is cut off there by more than the opening's surface.
/// </remarks>
internal static class OffsetDepths
{
    // How much of the thickness an edge may be off, as OffsetReach's segments stop short of it: the engine drops slivers of a wall's
    // faces, as over a small chamfer whose offset only just shows
    private const double Share = 0.02;

    // How much of the thickness the edges' own tolerances may excuse: past it they hide a gap, as a repair closes one by them
    private const double Excused = 0.05;

    // Beside the foot of what rises from an opening, how far off it and how far beneath the opening it is asked whether the wall was left there, in
    // thicknesses. A strip there is widest at the foot, so one of a face 0.01% nearer than the thickness is seen
    private const double Off = 0.003, Beneath = 0.00005;

    // Points along each edge of what rises from an opening
    private const int Feet = 8;

    // How deep beneath an opening wall that is no face's is asked for, by the thickness, and how far in from the opening's edge
    private const double Reach = 0.0001;
    private static readonly double[] Outwards = [0.0007, 0.003, 0.01, 0.03, 0.05, 0.1, 0.3, 0.6, 0.9, 1.3, 2];
    private const int Halvings = 10;

    // How much of the depth of wall beneath an opening may be a wedge that is no face's
    private const double Wedge = 0.2;

    // How far inside an edge of the result's own face there, by shares of the thickness
    private static readonly double[] Inside = [0.0007, 0.01, 0.1];

    internal static Diagnostic? Check(Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join, Shape result, string what)
    {
        if (openings.Count == 0)
        {
            return null;
        }
        double asked = Math.Abs(distance);
        var left = new HashSet<Shape>(openings.Select(static o => (Shape)o), ShapeComparer.Same);
        Face[] faces = [.. input.AllFaces()];
        if (distance < 0)
        {
            left.UnionWith(OffsetWalls.Smooth(faces, openings).Select(static f => (Shape)f));
        }
        Face[] kept = [.. faces.Where(f => !left.Contains(f))];
        if (kept.Length == 0)
        {
            return null;
        }
        if (distance < 0 && Strip(input, openings, asked, join, result, what) is { } strip)
        {
            return strip;
        }
        FaceDistances? skin = null;
        // Where the rim is cut: by the opening's surface run on
        Surface[] cuts = [.. openings.Select(static o => Tool.Surface(o)!)];
        bool rounds = left.Count > openings.Count;
        (Face Opening, Vector3D Up, Face[] Above)[]? feet = null;
        var walls = new OffsetWalls(input, kept, openings, distance, join);
        // What the input's own tolerances can put an edge off by is no fault of the wall's
        double excused = Math.Max(Excused * asked, 10 * input.AllVertices().Select(static v => Tool.Tolerance(v)).Append(0).Max());
        // The solid's own edges, which the wall's outside keeps, are none of its inner ones, by their points as they may be copies; and
        // an end is shared by three edges or more. Two of a point's roundings apart is only measured for nothing
        var tried = new HashSet<Shape>(ShapeComparer.Same);
        var points = new HashSet<(double, double, double)>();
        foreach (Edge edge in input.AllEdges())
        {
            if (!edge.IsDegenerate && Tool.Curve(edge, out double first, out double last) is { } curve)
            {
                points.Add(Rounded(curve.Value((first + last) / 2)));
            }
        }
        points.UnionWith(input.AllVertices().Select(static v => Rounded(v.Point)));
        foreach (Edge edge in result.AllEdges())
        {
            if (edge.IsDegenerate || !tried.Add(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            double loose = edge.AllVertices().Select(static v => Tool.Tolerance(v)).Append(Tool.Tolerance(edge)).Max(), allowed = Math.Max(Share * asked, Math.Min(10 * loose, excused));
            foreach (Point3D p in edge.AllVertices().Select(static v => v.Point).Prepend(curve.Value((first + last) / 2)))
            {
                if (!points.Add(Rounded(p)))
                {
                    continue;
                }
                if (walls.From(p) is not { } away || Math.Abs(away - asked) <= allowed)
                {
                    continue;
                }
                double depth = away;
                if (away < asked)
                {
                    // Nearer only a face whose wall ends at an opening between the two is no fault
                    if (distance > 0 || Beside(p).Walled(p, allowed) is not { } wall || wall >= asked - allowed || !((skin ??= new FaceDistances(faces)).To(p) > allowed) || Array.Exists(cuts, c => c.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= allowed)
                        // A corner looser than it is out of place can stand off a room that is right, and the result's tolerance is said
                        || loose >= asked - away && loose < asked && !Room(p, asked - away - allowed))
                    {
                        continue;
                    }
                }
                else if (rounds || walls.Beyond(p, allowed) is not { } past)
                {
                    continue;
                }
                else
                {
                    depth = past;
                }
                return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                    $"{what} is wrong: its wall is {depth:G4} thick at {LocalFrame.Said(p, "G6")}, where {asked:G4} was asked."));
            }
        }
        return null;

        // The walls that count at a point: straight beneath an opening not those of a round at its foot, nor of the face above that round (decision 89313)
        OffsetWalls Beside(Point3D p)
        {
            foreach ((Face opening, Vector3D up, Face[] above) in feet ??= distance < 0 && rounds ? [.. Footed(input, openings)] : [])
            {
                double depth = -new Vector3D(opening.AllVertices().First().Point, p).Dot(up);
                if (depth > -Tolerances.Linear && depth < asked && ((Shape)opening).Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? gap) && gap.Value <= depth + 100 * Tolerances.Linear)
                {
                    return new OffsetWalls(input, [.. kept.Where(f => !above.Any(a => a.IsSame(f)))], openings, distance, join);
                }
            }
            return walls;
        }

        // Whether the hollow reaches nearer a kept face than allowed: about a point that is so by this much, tried a quarter, a half and
        // nine tenths as far from it, each way, or anywhere, at points a twelfth of the solid's least side apart
        bool Room(Point3D p, double by)
        {
            for (int i = 0; i < 27; i++)
            {
                var way = new Vector3D(i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1);
                foreach (double share in i == 13 ? [] : new[] { 0.25, 0.5, 0.9 })
                {
                    if (Hollow(p + way * (share * by / way.Magnitude)))
                    {
                        return true;
                    }
                }
            }
            BoundingBox box = input.BoundsOrThrow(optimal: false);
            Vector3D size = box.Maximum - box.Minimum;
            double step = Math.Max(Math.Min(size.X, Math.Min(size.Y, size.Z)) / 12, Math.Max(size.X, Math.Max(size.Y, size.Z)) / 40);
            for (double x = step / 3; x < size.X; x += step)
            {
                for (double y = step / 3; y < size.Y; y += step)
                {
                    for (double z = step / 3; z < size.Z; z += step)
                    {
                        Point3D q = box.Minimum + new Vector3D(x, y, z);
                        if (walls.From(q) < asked - 2 * Share * asked && Hollow(q) && walls.Walled(q, allowed: Share * asked) < asked - 2 * Share * asked)
                        {
                            return true;
                        }
                    }
                }
            }
            return false;
        }

        bool Hollow(Point3D q) =>
            KeptClassifiers.Decided(result, q, Tolerances.Linear) == Containment.Out && KeptClassifiers.Decided(input, q, Tolerances.Linear) == Containment.In;

        static (double, double, double) Rounded(Point3D p) => (Math.Round(p.X, 5), Math.Round(p.Y, 5), Math.Round(p.Z, 5));
    }

    // The flat openings with a round at a foot on them, one that runs on smoothly from the opening and rises from it, each with those rounds and the faces that go
    // on from them wholly above the opening
    private static IEnumerable<(Face Opening, Vector3D Up, Face[] Above)> Footed(Shape input, IReadOnlyCollection<Face> openings)
    {
        Face[] faces = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
        foreach (Face opening in openings.Where(static o => new FaceSurfaceAdaptor(o, false).GetType() == SurfaceKind.Plane))
        {
            Vector3D up = OffsetPlugs.Normal(opening);
            Point3D on = opening.AllVertices().First().Point;
            bool Rises(Face face) => face.AllEdges().All(e => e.IsDegenerate || Tool.Curve(e, out double first, out double last) is { } curve
                && Enumerable.Range(0, Feet + 1).All(i => new Vector3D(on, curve.Value(first + (last - first) * i / Feet)).Dot(up) > -10 * Tolerances.Linear));
            Face[] rounds = [.. OffsetWalls.Smooth(faces, [opening]).Where(Rises)];
            if (rounds.Length > 0)
            {
                yield return (opening, up, [.. rounds, .. faces.Where(f => !rounds.Any(r => r.IsSame(f)) && f.AllEdges().Any(e => rounds.Any(r => r.AllEdges().Any(x => x.IsSame(e)))) && Rises(f))]);
            }
        }
    }

    // What a strip's error says, and by which it is known
    private const string Left = "left beneath the opened face";

    /// <summary>Whether an error is that of a strip of wall left beneath an opening (decision 89308), which is said before the reasons of the ways tried first.</summary>
    internal static bool IsStrip(Diagnostic said) => said.Message.Contains(Left, StringComparison.Ordinal);

    // Whether a point on a flat face's plane is on the face
    internal static Func<Point3D, bool> Held(Face face, double close, bool inside = false)
    {
        FaceSurfaceAdaptor surface = new(face, false);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return p => ((Shape)face).Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? gap) && gap.Value <= 100 * Tolerances.Linear;
        }
        var within = new FClass2d(face, close);
        CoordinateSystem frame = surface.Plane().CoordinateSystem;
        return p =>
        {
            Vector3D from = new(frame.Origin, p);
            Containment at = within.Perform(new Point2D(from.Dot(new Vector3D(frame.XDirection)), from.Dot(new Vector3D(frame.YDirection))));
            return at == Containment.In || !inside && at == Containment.On;
        };
    }

    // Whether a face on a flat opening's plane covers any of it: an edge of the face goes over the opening, at its ends or no further on than a quarter of the
    // thickness, or it lies just inside the opening's own edge
    private static bool ComesInOver(Face opening, Face face, double asked)
    {
        Func<Point3D, bool> inside = Held(opening, 100 * Tolerances.Linear, inside: true), held = Held(face, Tolerances.Linear);
        foreach (Edge edge in face.AllEdges())
        {
            if (edge.IsDegenerate || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            int steps = (int)Math.Clamp(4 * curve.Value(first).DistanceTo(curve.Value((first + last) / 2)) / asked * 2, 2 * Feet, 16 * Feet);
            for (int i = 0; i <= steps; i++)
            {
                if (inside(curve.Value(first + (last - first) * i / steps)))
                {
                    return true;
                }
            }
        }
        Vector3D up = OffsetPlugs.Normal(opening);
        return opening.AllEdges().Any(edge =>
        {
            if (edge.IsDegenerate || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                return false;
            }
            Point3D from = curve.Value(first + (last - first) * 0.5);
            Vector3D across = new Vector3D(from, curve.Value(first + (last - first) * 0.501)).Cross(up);
            return across.Magnitude > 0 && new[] { 1, -1 }.Any(way => from + across * (way * Off * asked / across.Magnitude) is var at && inside(at) && held(at));
        });
    }

    // Where along an edge to ask, by shares of it: evenly, no further apart than the thickness on all but the longest, and beside both ends, just short of the
    // wall of a face that meets the edge there and past it
    private static List<double> Places(Curve3D curve, double first, double last, double asked)
    {
        double length = 0;
        Point3D from = curve.Value(first);
        for (int i = 1; i <= 2 * Feet; i++)
        {
            Point3D to = curve.Value(first + (last - first) * i / (2 * Feet));
            length += from.DistanceTo(to);
            from = to;
        }
        int even = (int)Math.Clamp(length / asked, Feet, 4 * Feet);
        List<double> places = [.. Enumerable.Range(0, even).Select(i => (i + 0.5) / even)];
        foreach (double off in (ReadOnlySpan<double>)[0.003, 1.01, 1.1])
        {
            if (off * asked < length / 2)
            {
                places.Add(off * asked / length);
                places.Add(1 - off * asked / length);
            }
        }
        return places;
    }

    // At least how far a box is from every point between two
    private static double Apart(in BoundingBox box, Point3D a, Point3D b)
    {
        if (box.IsEmpty)
        {
            return 0;
        }
        double x = Gap(box.Minimum.X, box.Maximum.X, a.X, b.X), y = Gap(box.Minimum.Y, box.Maximum.Y, a.Y, b.Y), z = Gap(box.Minimum.Z, box.Maximum.Z, a.Z, b.Z);
        return Math.Sqrt(x * x + y * y + z * z);

        static double Gap(double least, double most, double a, double b) => Math.Max(0, Math.Max(least - Math.Max(a, b), Math.Min(a, b) - most));
    }

    // The error where wall is left just beneath a flat opening that only faces across the opening are near enough to have there (decision 89308): the round
    // end of the wall under a step or boss lower than the thickness goes on past its side. Asked about the foot of each edge above the opening, and
    // about the opening's own edges, where anything rises from it
    // Without a result, asked of a wall that couldn't be made: whether what rises beside an opening is lower than the wall, which would leave a strip there
    internal static Diagnostic? Strip(Shape input, IReadOnlyCollection<Face> openings, double asked, JoinKind join, Shape? result, string what)
    {
        double close = 10 * Tolerances.Linear, depth = Math.Max(Beneath * asked, 2 * close), off = Off * asked;
        var plains = new Dictionary<Shape, PlainFace>(ShapeComparer.Same);
        Face[]? kept = null;
        (Face Face, BoundingBox Within)[]? boxed = null;
        OffsetWalls? walls = null;
        foreach (Face opening in openings)
        {
            if (new FaceSurfaceAdaptor(opening, false).GetType() != SurfaceKind.Plane)
            {
                continue;
            }
            Vector3D up = OffsetPlugs.Normal(opening);
            Point3D on = opening.AllVertices().First().Point;
            double Above(Point3D p) => new Vector3D(on, p).Dot(up);
            // Wall just beneath the opening has its top on the opening's plane, so where no face of the result there comes in over the opening, there is none to ask about
            Face[]? tops = result is null ? null : [.. result.Value.AllFaces().Where(f => f.AllEdges().All(e => e.IsDegenerate || Tool.Curve(e, out double first, out double last) is { } curve
                && Enumerable.Range(0, 5).All(i => Math.Abs(Above(curve.Value(first + (last - first) * i / 4))) <= Math.Max(Reach * asked, 10 * close)))).Where(f => ComesInOver(opening, f, asked))];
            if (tops is { Length: 0 })
            {
                continue;
            }
            Func<Point3D, bool>[]? rims = tops is null ? null : [.. tops.Select(static f => Held(f, Tolerances.Linear))];
            Func<Point3D, bool> within = Held(opening, Tolerances.Linear);
            BoundingBox near = opening.BoundsOrThrow(optimal: false).Enlarged(close), around = near.Enlarged(off);
            var feet = new List<Point3D>();
            bool rises = false;
            foreach (Edge edge in input.AllEdges())
            {
                if (edge.IsDegenerate || Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
                    continue;
                }
                for (int i = 0; i <= Feet; i++)
                {
                    Point3D from = curve.Value(first + (last - first) * i / Feet);
                    double above = Above(from);
                    if (above > -close && above < asked && around.Contains(from - up * above))
                    {
                        rises |= above > close;
                        feet.Add(from - up * above);
                    }
                }
            }
            // The faces that rise from the opening's edge, a round that runs on smoothly from it too: their walls end at its plane (decision 89313)
            Face[] ending = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)) && f.AllEdges().Any(e => opening.AllEdges().Any(o => o.IsSame(e)))
                && f.AllEdges().Any(e => !e.IsDegenerate && Tool.Curve(e, out double first, out double last) is { } curve && Enumerable.Range(0, Feet + 1).Any(i => Above(curve.Value(first + (last - first) * i / Feet)) > close)))];
            if (!rises && ending.Length == 0)
            {
                continue;
            }
            Vector3D one = (Math.Abs(up.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(up);
            one *= off / one.Magnitude;
            Vector3D other = up.Cross(one);
            foreach (Point3D foot in feet)
            {
                foreach (Vector3D aside in (ReadOnlySpan<Vector3D>)[one, other, one * -1, other * -1])
                {
                    Point3D at = foot + aside, p = at - up * depth;
                    if (!On(at) || KeptClassifiers.Decided(result ?? input, p, Tolerances.Linear) != Containment.In || !Open(at + up * depth))
                    {
                        continue;
                    }
                    // All the faces kept, and those that run on smoothly from an opening too
                    kept ??= [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
                    walls ??= new OffsetWalls(input, kept, openings, -asked, join);
                    if (walls.From(p) < asked && !Close(p).Any(f => Reaches(f, p)) && !walls.IsCarried(p, close, ending))
                    {
                        if (Said(p, low: true) is { } said)
                        {
                            return said;
                        }
                    }
                }
            }

            // Further out, and beneath an edge higher than the wall, as where a round side leans in over the opening: the wall of a face above can come beneath it there
            // too. Straight down from the opening such wall ends in the room, and where it ends every face near enough is across the opening. Where it goes on down
            // into wall that comes by way of the solid it is that wall's
            if (result is null)
            {
                continue;
            }
            (Face Face, BoundingBox Box)[] risers = [.. Kept().Select(static f => (f, f.BoundsOrThrow(optimal: false))).Where(r => Highest(r.Item2) > close)];
            var sound = new HashSet<Point3D>();
            var nobodys = new Dictionary<Point3D, bool>();
            BoundingBox[] rising = [.. Kept().Select(static f => f.BoundsOrThrow(optimal: false)).Where(b => Highest(b) > close).Select(b => b.Enlarged(2 * asked))];
            if (rising.Length == 0)
            {
                continue;
            }
            foreach (Edge edge in opening.AllEdges())
            {
                if (edge.IsDegenerate || Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
                    continue;
                }
                foreach (double place in Places(curve, first, last, asked))
                {
                    Point3D from = curve.Value(first + (last - first) * place);
                    Vector3D across = new Vector3D(from, curve.Value(first + (last - first) * (place + (place < 0.5 ? 0.001 : -0.001)))).Cross(up);
                    if (!(across.Magnitude > 0))
                    {
                        continue;
                    }
                    across *= asked / across.Magnitude;
                    foreach (Vector3D inwards in (ReadOnlySpan<Vector3D>)[across, across * -1])
                    {
                        if (!MayCome(from, from + inwards * Outwards[^1]))
                        {
                            continue;
                        }
                        // At each distance where there is such wall, and just short of where it ends: there what goes down by way of the solid may have ended before it
                        double held = double.NaN;
                        foreach (double share in Outwards)
                        {
                            if (Under(from + inwards * share))
                            {
                                if (Stray(from + inwards * share) is { } said)
                                {
                                    return said;
                                }
                                held = share;
                            }
                            else if (!double.IsNaN(held))
                            {
                                double past = share;
                                for (int k = 0; k < Halvings; k++)
                                {
                                    double middle = (held + past) / 2;
                                    (held, past) = Under(from + inwards * middle) ? (middle, past) : (held, middle);
                                }
                                if (Stray(from + inwards * held) is { } said)
                                {
                                    return said;
                                }
                                held = double.NaN;
                            }
                        }
                    }
                }
            }

            // And along the edges of those faces themselves, just inside each: such wall may be no wider than a channel across a step, anywhere along the opening
            foreach (Edge edge in tops!.SelectMany(static f => f.AllEdges()))
            {
                if (edge.IsDegenerate || Tool.Curve(edge, out double first, out double last) is not { } curve)
                {
                    continue;
                }
                foreach (double place in Places(curve, first, last, asked))
                {
                    Point3D from = curve.Value(first + (last - first) * place);
                    Vector3D across = new Vector3D(from, curve.Value(first + (last - first) * (place + (place < 0.5 ? 0.001 : -0.001)))).Cross(up);
                    if (!(across.Magnitude > 0) || !Array.Exists(rising, b => b.Contains(from)))
                    {
                        continue;
                    }
                    across *= asked / across.Magnitude;
                    foreach (double share in Inside)
                    {
                        foreach (Point3D at in (ReadOnlySpan<Point3D>)[from + across * share, from - across * share])
                        {
                            if (MayCome(at, at) && Under(at) && Stray(at) is { } said)
                            {
                                return said;
                            }
                        }
                    }
                }
            }

            bool On(Point3D at) => near.Contains(at) && within(at) && (rims is null || Array.Exists(rims, r => r(at)));

            // Whether a point is on the opening, in the open, with wall just beneath it
            bool Under(Point3D at) => Array.Exists(rising, b => b.Contains(at)) && On(at) && KeptClassifiers.Decided(result.Value, at - up * (Reach * asked), Tolerances.Linear) == Containment.In && Open(at + up * depth);

            // The error where the wall beneath such a point is no face's: where it ends in the room, or at its top. A wall that comes by way of the solid may have a thin
            // wedge above it that is no face's. So at the top alone it is wrong only where it is so for a fifth of its depth, or goes down into the wall of
            // another face, as over a hole, or doesn't end in the room
            Diagnostic? Stray(Point3D at)
            {
                Point3D top = at - up * (Reach * asked);
                // The edges of two faces run together: what a point was found to be once, it is again. Where no face above is near enough it is none of theirs, and down along a face that is near enough all the way it is that face's
                if (!sound.Add(at) || !MayCome(at, at) || IsAlong(top, at - up * asked))
                {
                    return null;
                }
                Point3D? end = Bottom(at);
                bool stray = end is { } last && Nobodys(last)
                    || Nobodys(top) && !(end is { } low && !Nobodys(at + new Vector3D(at, low) * Wedge) && KeptClassifiers.Decided(input, low - up * (3 * close), Tolerances.Linear) == Containment.In
                        && Close(low).Any(f => Owns(f, low) && f.Distance(ShapeFactory.VertexAt(top)).TryGetValue(out DistanceResult? to) && to.Value < asked));
                return stray ? Said(top, low: false) : null;
            }

            // Whether a point of the wall is nearer than the thickness only to faces across the opening
            bool Nobodys(Point3D p)
            {
                if (!nobodys.TryGetValue(p, out bool known))
                {
                    known = Walls().From(p) < asked && !IsPlainly(p) && !Close(p).Any(f => MayReach(f, p) && Owns(f, p)) && !Walls().IsCarried(p, close, ending);
                    nobodys.Add(p, known);
                }
                return known;
            }

            // Whether a point is some face's by that face's plane or cylinder alone, straight beneath the opening's plane, before any distance from a face's edges is measured
            bool IsPlainly(Point3D p) => Close(p).Any(f => Plain(f).Nearest(p) is { } foot && foot.DistanceTo(p) < asked && Above(foot) < -2 * close);

            // Whether a face can be near enough to a point by its surface, run on without end
            bool MayReach(Face face, Point3D p) => !(Plain(face).AtLeast(p) > asked * (1 + Beneath) + 2 * close);

            // Whether a face that comes above the opening can be within the thickness of any point between two on the opening. Of wall beneath a point that is no face's
            // the nearest face is above, so no further from the point itself
            bool MayCome(Point3D a, Point3D b) => Array.Exists(risers, r => Apart(r.Box, a, b) < asked + 2 * close && Plain(r.Face).AtLeast(a, b) < asked + 2 * close);

            // Whether straight down from one point to another it is all one flat face's, that runs beside it: one with no corner that turns in, so that what is beside
            // both ends is beside all between
            bool IsAlong(Point3D top, Point3D deep) => Close(top).Any(f => Plain(f).IsBeside(top, deep, asked, close));

            PlainFace Plain(Face face)
            {
                if (!plains.TryGetValue(face, out PlainFace? plain))
                {
                    plains.Add(face, plain = new PlainFace(face));
                }
                return plain;
            }

            // The kept faces that can be within the thickness of a point, by their boxes
            IEnumerable<Face> Close(Point3D p) => (boxed ??= [.. Kept().Select(f => (f, f.BoundsOrThrow(optimal: false).Enlarged(asked * (1 + 2 * Beneath) + 2 * close)))])
                .Where(f => f.Within.Contains(p)).Select(static f => f.Face);

            Face[] Kept() => kept ??= [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];

            OffsetWalls Walls() => walls ??= new OffsetWalls(input, Kept(), openings, -asked, join);

            double Highest(BoundingBox b) => Above(new Point3D(up.X > 0 ? b.Maximum.X : b.Minimum.X, up.Y > 0 ? b.Maximum.Y : b.Minimum.Y, up.Z > 0 ? b.Maximum.Z : b.Minimum.Z));

            // Where wall beneath a point of the opening ends in the room, or null: there is none, or it is as deep as the wall is thick
            Point3D? Bottom(Point3D at)
            {
                bool Wall(double down) => KeptClassifiers.Decided(result.Value, at - up * down, Tolerances.Linear) == Containment.In;
                double within = Reach * asked;
                double past = within;
                while (Wall(past))
                {
                    if (past > asked)
                    {
                        return null;
                    }
                    (within, past) = (past, past * 1.5);
                }
                while (past - within > close)
                {
                    double middle = (within + past) / 2;
                    (within, past) = Wall(middle) ? (middle, past) : (within, middle);
                }
                return at - up * within;
            }

            // Whether the wall at a point beneath the opening is a face's, by a way that comes through the opening's plane in the solid
            bool Owns(Face face, Point3D p)
            {
                if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
                {
                    return true;
                }
                if (found.Value > asked * (1 + Beneath) + close)
                {
                    return false;
                }
                Point3D from = found.Solutions[0].PointOnA;
                double above = Above(from), under = -Above(p);
                return above <= close || Array.Exists(ending, e => e.IsSame(face)) ? Reaches(face, p) : !Open(p + (from - p) * (under / (above + under)) + up * depth);
            }

            bool Open(Point3D p) => KeptClassifiers.Decided(input, p, Tolerances.Linear) == Containment.Out;

            // At the foot of something lower than the wall, it says how high that is: a wall no thicker has no round end there. Anywhere else no wall is known that opens it
            Diagnostic? Said(Point3D p, bool low)
            {
                // How high the lowest kept face goes above it, of those near enough to have wall here that don't meet the opening; where all of them do, the highest
                var rising = Kept().Where(f => f.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? to) && to.Value <= asked)
                    .Select(f => (Meets: Array.Exists(ending, e => e.IsSame(f)), High: f.AllVertices().Select(v => Above(v.Point)).Append(0).Max())).Where(f => f.High > close).ToArray();
                double rise = Array.Exists(rising, static f => !f.Meets) ? rising.Where(static f => !f.Meets).Min(static f => f.High)
                    : rising.Length > 0 ? rising.Max(static f => f.High) : double.PositiveInfinity;
                if (result is null && !(rise < asked))
                {
                    return null;
                }
                string at = LocalFrame.Said(p, "G6");
                return Diagnostic.Error(DiagnosticCode.InvalidResult, low && rise < asked
                    ? string.Create(CultureInfo.InvariantCulture, $"{what} {(result is null ? "can't be made: wall would be" : "isn't right: wall is")} {Left} at {at}, beside a rise of {rise:G4}, lower than the wall of {asked:G4}. A wall thinner than the rise may work.")
                    : $"{what} isn't right: wall is {Left} at {at}. The wall is too thick to leave it open there.");
            }

            // Whether a face is within the thickness of a point beneath the opening by a way through the solid: one that cuts across no more than the corner of
            // the hollow above the opening counts, as beside a groove in its side. The wall of one that rises from
            // the opening's edge ends at its plane, so only what of that face is beneath it counts
            bool Reaches(Face face, Point3D p)
            {
                if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
                {
                    return true;
                }
                if (found.Value > asked * (1 + Beneath))
                {
                    return false;
                }
                Point3D from = found.Solutions[0].PointOnA;
                double above = Above(from);
                return above < -close
                    || (Array.Exists(ending, e => e.IsSame(face))
                        ? face.AllEdges().Any(e => !e.IsDegenerate && e.AsShape().Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? to) && !to.Solutions.IsDefaultOrEmpty
                            && to.Value < asked && Above(to.Solutions[0].PointOnA) < -close)
                        : above <= close || !Array.Exists([0.25, 0.5, 0.75], share => Open(p + (from - p) * share)));
            }
        }
        return null;
    }
}

/// <summary>What a flat or a cylindrical face says of points without its edges: quick answers for many points, each the same as the face's distance gives (decision 89308).</summary>
internal sealed class PlainFace
{
    private readonly Face _face;
    private readonly Surface? _surface;
    private readonly bool _flat;
    private readonly double _radius = double.NaN;
    private readonly Vector3D _out;
    private readonly Point3D _on;

    // The sides of a flat face with straight edges and no corner that turns in: a point of each and the way in from it
    private readonly (Point3D On, Vector3D In)[]? _sides;
    private FClass2d? _within;

    public PlainFace(Face face)
    {
        _face = face;
        FaceSurfaceAdaptor surface = new(face, false);
        _flat = surface.GetType() == SurfaceKind.Plane;
        if (surface.GetType() == SurfaceKind.Cylinder)
        {
            _radius = surface.Cylinder().Radius;
        }
        if (!_flat && double.IsNaN(_radius))
        {
            return;
        }
        _surface = Tool.Surface(face);
        if (_flat)
        {
            Vector3D normal = new(surface.Plane().Axis.Direction);
            _out = normal * (1 / normal.Magnitude);
            _on = surface.Plane().Axis.Origin;
            _sides = Sides(face, _out);
        }
    }

    /// <summary>At least how far the face is from a point, by its surface; 0 where that isn't known.</summary>
    public double AtLeast(Point3D p) => _surface is not null && _surface.TryProjectNearest(p, out var foot) ? foot.Point.DistanceTo(p) : 0;

    /// <summary>At least how far the face is from every point between two, by its surface; 0 where that isn't known.</summary>
    public double AtLeast(Point3D a, Point3D b)
    {
        if (!_flat || a == b)
        {
            return a == b ? AtLeast(a) : 0;
        }
        double from = new Vector3D(_on, a).Dot(_out), to = new Vector3D(_on, b).Dot(_out);
        return from * to > 0 ? Math.Min(Math.Abs(from), Math.Abs(to)) : 0;
    }

    /// <summary>The point of the face nearest to a point, where that is well inside the face and the only one, or null.</summary>
    public Point3D? Nearest(Point3D p)
    {
        if (_surface is null || !_surface.TryProjectNearest(p, out var foot) || Math.Abs(foot.Point.DistanceTo(p) - _radius) < 0.01 * _radius)
        {
            return null;
        }
        return (_within ??= new FClass2d(_face, Tolerances.Linear)).Perform(new Point2D(foot.U, foot.V)) == Containment.In ? foot.Point : null;
    }

    /// <summary>Whether two points are nearer than <paramref name="most"/> to a flat face that runs along from one to the other, each straight out from
    /// inside it by more than <paramref name="close"/>.</summary>
    public bool IsBeside(Point3D a, Point3D b, double most, double close)
    {
        if (_sides is null || !(Math.Abs(new Vector3D(a, b).Dot(_out)) < Tolerances.Linear) || !(Math.Abs(new Vector3D(_sides[0].On, a).Dot(_out)) < most - close))
        {
            return false;
        }
        return Array.TrueForAll(_sides, s => new Vector3D(s.On, a).Dot(s.In) > close && new Vector3D(s.On, b).Dot(s.In) > close);
    }

    private static (Point3D On, Vector3D In)[]? Sides(Face face, Vector3D normal)
    {
        Point3D[] corners = [.. face.AllVertices().Select(static v => v.Point)];
        var sides = new List<(Point3D, Vector3D)>();
        foreach (Edge edge in face.AllEdges())
        {
            if (edge.IsDegenerate || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                return null;
            }
            Point3D from = curve.Value(first);
            Vector3D along = new(from, curve.Value(last));
            if (!(along.Magnitude > Tolerances.Linear) || new EdgeCurveAdaptor((Edge)edge.AsShape().Oriented(Orientation.Forward)).GetType() != CurveKind.Line)
            {
                return null;
            }
            Vector3D way = normal.Cross(along);
            way *= 1 / way.Magnitude;
            double[] across = [.. corners.Select(c => new Vector3D(from, c).Dot(way))];
            if (across.Min() < -Tolerances.Linear && across.Max() > Tolerances.Linear)
            {
                return null;
            }
            sides.Add((from, across.Max() > Tolerances.Linear ? way : way * -1));
        }
        return sides.Count > 2 ? [.. sides] : null;
    }
}

/// <summary>
/// Where the wall of a solid's kept faces can reach (decisions 87904 and 87907): the distance from them with round joins, and
/// with mitred ones, and where a wall is carried on to an opening, the distance along the normal of each.
/// </summary>
internal sealed class OffsetWalls(Shape input, Face[] kept, IReadOnlyCollection<Face> openings, double distance, JoinKind join)
{
    // The sine of the angle between two faces under which they aren't taken to meet, some 3 degrees
    private const double Sliver = 0.05;

    // The same of a wall and the opening it ends at, at a hollow edge: the angle under which Hollows takes the two to run on smoothly
    private const double Shallow = 1e-6;

    // How far off square, as the cosine of the angle between them, two faces may meet and count as square; and where along an edge that is asked
    private const double Upright = 1e-6;
    private const int EdgePoints = 9;

    // Points along an edge at which its mitre is looked at
    private const int MitrePoints = 5;

    private readonly FaceDistances _from = new(kept);
    private readonly double _asked = Math.Abs(distance);
    private Dictionary<Shape, List<Face>>? _around, _lids;
    private Dictionary<Shape, Face>? _hollows;
    private HashSet<Shape>? _open;
    private Shape _held;
    private readonly Dictionary<Shape, (Point3D On, Vector3D In)?> _flat = new(ShapeComparer.Same);
    private readonly Dictionary<Shape, bool> _mitred = new(ShapeComparer.Same);

    /// <summary>The faces that run on smoothly from an opening, at an edge or a corner: rounds beside it.</summary>
    public static IEnumerable<Face> Smooth(IEnumerable<Face> faces, IReadOnlyCollection<Face> openings)
    {
        Dictionary<Shape, List<Face>> lids = Around(openings);
        return faces.Where(face => !openings.Any(o => o.IsSame(face)) && face.AllVertices().Any(
            v => lids.GetValueOrDefault(v, []).Any(lid => Normal(face, v.Point) is { } a && Normal(lid, v.Point) is { } b && a.Cross(b).Magnitude < Sliver && a.Dot(b) > 0)));
    }

    /// <summary>Whether a face that isn't flat has its wall carried on to an opening, inwards: whether it meets one at an edge or a corner
    /// other than squarely. Square to a flat opening the wall ends on it, with nothing to carry on.</summary>
    public static bool Curves(IEnumerable<Face> faces, IReadOnlyCollection<Face> openings)
    {
        Dictionary<Shape, List<Face>> lids = Around(openings);
        return openings.Count > 0 && faces.Any(face => !openings.Any(o => o.IsSame(face)) && !Flat(face)
                                                       && Around([face]).Keys.Any(of => lids.GetValueOrDefault(of, []).Any(lid => !Flat(lid) || !Square(face, lid, of))));

        static bool Flat(Face face) => new FaceSurfaceAdaptor(face, false).GetType() == SurfaceKind.Plane;

        static bool Square(Face face, Face lid, Shape of) =>
            On(of).ToArray() is { Length: > 0 } at && at.All(p => Normal(face, p) is { } a && Normal(lid, p) is { } b && Math.Abs(a.Dot(b)) < Upright);

        static IEnumerable<Point3D> On(Shape of)
        {
            if (of.Type == ShapeKind.Vertex)
            {
                return of.AllVertices().Select(static v => v.Point);
            }
            return Tool.Curve(of.AllEdges().First(), out double first, out double last) is { } curve
                ? Enumerable.Range(0, EdgePoints).Select(k => curve.Value(first + (last - first) * k / (EdgePoints - 1))) : [];
        }
    }

    /// <summary>How far a point is from the nearest kept face, or null where that can't be measured.</summary>
    public double? From(Point3D p) => _from.To(p);

    /// <summary>How far past the wall's thickness a point is, as measured from the solid, where it is further than that by more
    /// than <paramref name="allowed"/>; null where it isn't, or it can't be told.</summary>
    /// <remarks><paramref name="inFront"/> (decision 89303) asks more of a mitre before it holds a point: that the point is before
    /// both faces of the mitre's edge, or past the edge from both, as a mitre's points are. Without it a point further from every face than the
    /// thickness is let off by any edge near enough whose faces' surfaces, run on, it lies behind. And that the edge has a mitre:
    /// a seam has none, nor has an edge where the two faces run on smoothly, or where their walls overlap. And that a wall carried on past an
    /// opened edge is asked of only on the far side of that edge.</remarks>
    public double? Beyond(Point3D p, double allowed, bool inFront = false)
    {
        // The edge that held the last point is asked first about the next: a point held is in the wall, whatever else is so of it
        if (!_held.IsDefault && Holds(_held, p, allowed, inFront))
        {
            return null;
        }
        if (_from.To(p, out Face near) is not { } away || !(away > _asked + allowed)
            || Past(p, near, allowed) is not { } past || !(past > _asked + allowed))
        {
            return null;
        }
        // Inwards a wall runs on past its face's edge at an opening until it meets that opening, however far, as the solid's own planes do: a
        // point the thickness from the face's surface, run on, is its wall's
        if (distance < 0 && openings.Count > 0 && kept.Any(f => RunsOn(f, p, allowed)))
        {
            return null;
        }
        // A mitred corner's tip can be nearer another face than its own edge, and so can a wall carried on to an opening, whichever the
        // join: held by any edge no further off than its faces' walls can meet, and with round joins only before all of those faces
        // and in the walls of all; a mitre is in the walls of all its faces
        foreach (Shape of in Sides.Keys)
        {
            if (of.Type == ShapeKind.Edge && (join != JoinKind.Arc || Open.Contains(of)) && Near(of, p, allowed, inFront) && Holds(of, p, allowed, inFront))
            {
                _held = of;
                return null;
            }
        }
        return past;
    }

    // Whether a point can be in the walls of an edge's faces by those of them that are flat: a quick no, before the edge is measured
    private bool Near(Shape edge, Point3D p, double allowed, bool inFront)
    {
        bool before = !inFront || join == JoinKind.Arc;
        foreach (Face face in Sides[edge])
        {
            if (!_flat.TryGetValue(face, out (Point3D On, Vector3D In)? plane))
            {
                FaceSurfaceAdaptor surface = new(face, false);
                plane = surface.GetType() == SurfaceKind.Plane && Normal(face, surface.Plane().Origin) is { } normal ? (surface.Plane().Origin, normal * Math.Sign(distance)) : null;
                _flat.Add(face, plane);
            }
            double? along = plane is { } at ? (p - at.On).Dot(at.In) : null;
            if (along > _asked + 2 * allowed)
            {
                return false;
            }
            // Behind every one of them it is in no mitre
            before |= !(along < -2 * allowed);
        }
        return before;
    }

    /// <summary>Whether a point is in a wall carried on past its face: in a mitre, or past an edge of an opening as far as the opening's surface. The walls of
    /// the faces <paramref name="ending"/> end at that edge.</summary>
    public bool IsCarried(Point3D p, double allowed, Face[]? ending = null)
    {
        return kept.Any(f => !Ends(f) && RunsOn(f, p, allowed))
            || Sides.Any(s => s.Key.Type == ShapeKind.Edge && (Open.Contains(s.Key) ? !s.Value.Exists(Ends) : join != JoinKind.Arc) && Holds(s.Key, p, allowed, inFront: true));

        bool Ends(Face face) => ending is not null && Array.Exists(ending, e => e.IsSame(face));
    }

    private HashSet<Shape> Open => _open ??= new(openings.SelectMany(static o => o.AllEdges().Select(static e => (Shape)e).Concat(o.AllVertices().Select(static v => (Shape)v))), ShapeComparer.Same);

    private Dictionary<Shape, List<Face>> Sides => _around ??= Around(kept);

    // Whether the walls an opening's edge is of can be carried on to the point. They end at the opening's surface: at a hollow edge, as
    // a slot's floor meets the side that is opened, that surface runs on into the solid, and the floor's wall stops there. At a corner,
    // whether those of any edge there can
    private bool Reaches(Shape of, Point3D p, double allowed) =>
        of.Type == ShapeKind.Edge ? !Hollows.TryGetValue(of, out Face lid) || !Behind(lid, p, allowed)
        : !Hollows.Any(h => HasCorner(h.Key, of)) || Lids.Keys.Any(e => e.Type == ShapeKind.Edge && HasCorner(e, of) && Reaches(e, p, allowed));

    private bool RunsOn(Face face, Point3D p, double allowed) =>
        Along(face, p) is { } along && along >= -allowed && along <= _asked + allowed
        && face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) && !found.Solutions.IsDefaultOrEmpty && found.Solutions[0] is var to
        && to.FeatureKindA != ClosestFeatureKind.Face && Open.Contains(to.FeatureA) && Reaches(to.FeatureA, p, allowed);

    /// <summary>
    /// How far a point is from the nearest kept face whose wall can reach it: a wall ends at the surface of an opening its face meets at
    /// a hollow edge, so of a point past that surface, only what of the face is past it too counts. A wall goes in from its face, so what of
    /// a face is seen from the point only across the outside doesn't count either. Null where that can't be measured.
    /// </summary>
    public double? Walled(Point3D p, double allowed)
    {
        double nearest = double.PositiveInfinity;
        foreach (Face face in kept)
        {
            Face[] lids = [.. face.AllEdges().Where(e => Hollows.ContainsKey(e)).Select(e => Hollows[e])];
            if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
            {
                return null;
            }
            if (!Ends(found.Solutions[0].PointOnA))
            {
                nearest = Math.Min(nearest, found.Value);
                continue;
            }
            foreach (Edge edge in face.AllEdges().Where(e => !e.IsDegenerate && !Hollows.ContainsKey(e)))
            {
                if (Nearest(edge, p) is not { } to)
                {
                    return null;
                }
                nearest = Ends(to.At) ? nearest : Math.Min(nearest, to.At.DistanceTo(p));
            }

            bool Ends(Point3D from) => Array.Exists(lids, lid => !Behind(lid, from, allowed) && Behind(lid, p, -allowed))
                || Array.Exists([0.25, 0.5, 0.75], share => KeptClassifiers.Decided(input, p + (from - p) * share, Tolerances.Linear) == Containment.Out);
        }
        return nearest;
    }

    private static bool HasCorner(Shape edge, Shape corner) => edge.AllVertices().Any(v => v.AsShape().IsSame(corner));

    // Whether a point is on the solid's side of a face's surface, run on
    private static bool Behind(Face lid, Point3D p, double allowed) =>
        Tool.Surface(lid)!.TryProjectNearest(p, out var foot) && Normal(lid, foot.Point) is { } normal && (p - foot.Point).Dot(normal) < -allowed;

    // The hollow edges between an opening and a face kept, with the opening
    private Dictionary<Shape, Face> Hollows => _hollows ??= Lids.Where(l => l.Key.Type == ShapeKind.Edge && Sides.GetValueOrDefault(l.Key, []) is [var side]
            && ChFi3d.DefineConnectType((Edge)l.Key, l.Value[0], side, 1e-6, false) == TypeOfConcavity.Concave)
        .ToDictionary(static l => l.Key, static l => l.Value[0], ShapeComparer.Same);

    /// <summary>The kept faces whose wall ends at an opening's surface, for meeting it at a hollow edge, each with that opening.</summary>
    public IEnumerable<(Face Lid, Face Side)> Ending => Hollows.Select(h => (h.Value, Sides[h.Key][0]));

    private Dictionary<Shape, List<Face>> Lids => _lids ??= Around(openings);

    private double? Past(Point3D p, Face face, double allowed)
    {
        if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
        {
            return null;
        }
        DistanceSolution to = found.Solutions[0];
        if (to.FeatureKindA == ClosestFeatureKind.Face)
        {
            return found.Value;
        }
        return (join == JoinKind.Arc && !Open.Contains(to.FeatureA)) || !Reaches(to.FeatureA, p, allowed) ? found.Value : Slabs(p, to.FeatureA, to.PointOnA)?.Most;
    }

    /// <summary>Whether a point is shown to be in the mitre of a sharp edge, away from any opening: within the thickness of the surfaces of both its
    /// faces, run on, and before both (decision 89304).</summary>
    public bool InMitre(Point3D p, double allowed) =>
        join != JoinKind.Arc && Sides.Keys.Any(of => of.Type == ShapeKind.Edge && !Open.Contains(of) && Holds(of, p, allowed, inFront: true));

    /// <summary>Points in the mitres of sharp edges away from any opening, short of a mitre's own edge by some of the thickness, each with the point of
    /// the solid's edge it is in from, and a face of that edge.</summary>
    public IEnumerable<(Point3D From, Point3D At, Face Of)> Mitres(double shy)
    {
        foreach (Shape of in Sides.Keys)
        {
            if (join == JoinKind.Arc || of.Type != ShapeKind.Edge || Open.Contains(of) || !Mitred(of) || Sides[of] is not [var one, var other] || Tool.Curve((Edge)of, out double first, out double last) is not { } curve)
            {
                continue;
            }
            for (int i = 0; i < MitrePoints; i++)
            {
                Point3D from = curve.Value(first + (last - first) * (i + 0.5) / MitrePoints);
                if (Normal(one, from) is not { } a || Normal(other, from) is not { } b || !(1 + a.Dot(b) > Sliver))
                {
                    continue;
                }
                Point3D at = from + (a + b) * (Math.Sign(distance) * (_asked - shy) / (1 + a.Dot(b)));
                if (Holds(of, at, -shy / 2, inFront: true))
                {
                    yield return (from, at, one);
                }
            }
        }
    }

    /// <summary>The points where the walls of a sharp edge's two faces meet, away from any opening, each with the way that leads out of the one wall as far as
    /// into the other.</summary>
    public IEnumerable<(Point3D At, Vector3D Apart)> Tips()
    {
        foreach (Shape of in Sides.Keys)
        {
            if (join == JoinKind.Arc || of.Type != ShapeKind.Edge || Open.Contains(of) || !Mitred(of) || Sides[of] is not [var one, var other] || Tool.Curve((Edge)of, out double first, out double last) is not { } curve)
            {
                continue;
            }
            for (int i = 0; i < MitrePoints; i++)
            {
                Point3D from = curve.Value(first + (last - first) * (i + 0.5) / MitrePoints);
                if (Normal(one, from) is { } a && Normal(other, from) is { } b && 1 + a.Dot(b) > Sliver && 1 - a.Dot(b) > Sliver)
                {
                    yield return (from + (a + b) * (distance / (1 + a.Dot(b))), (a - b) / (1 - a.Dot(b)));
                }
            }
        }
    }

    // Whether a point is in the walls of an edge's faces, carried on past it, or of its corner's, no further off than they can meet
    private bool Holds(Shape of, Point3D p, double allowed, bool inFront)
    {
        if (inFront && !Mitred(of) || !Reaches(of, p, allowed) || Nearest(of, p) is not { } to)
        {
            return false;
        }
        // The wall of a face is carried on past an opened edge, not from it back over the face
        if (inFront && Open.Contains(of) && Sides.GetValueOrDefault(of, []) is [var side] && !IsPast((Edge)of, side, to.At, p, allowed))
        {
            return false;
        }
        Shape on = to.Corner.IsDefault ? of : to.Corner;
        // A mitre goes round its edge, from the wall of one face to the other's: where the two meet sharper than square, also behind one of them run on past
        // the edge. Past the edge's end it is still those two faces'
        if (inFront && join != JoinKind.Arc && !Open.Contains(of) && Sides[of] is { Count: 2 } own)
        {
            return to.At.DistanceTo(p) <= Meet(to.At, on) + allowed
                && (InWalls(p, own, to.At, -allowed, allowed) || InWalls(p, own, to.At, -_asked - allowed, allowed) && own.TrueForAll(f => IsPast((Edge)of, f, to.At, p, allowed)))
                && (to.Corner.IsDefault || Slabs(p, [.. Sides[on].Where(f => !own.Any(o => o.IsSame(f)) && !Ends(f, on))], to.At) is not { } others || others.Most <= _asked + allowed);
        }
        return to.At.DistanceTo(p) <= Meet(to.At, on) + allowed
            && Slabs(p, on, to.At) is ({ } least, { } most) && most <= _asked + allowed && (join != JoinKind.Arc || least >= -allowed)
            && (!inFront || join == JoinKind.Arc || InFront(p, on, to.At, allowed));
    }

    // Whether a face at a corner cuts short the hollow, inwards, that a mitre there goes round, and so doesn't bound it: where it meets another kept face at a
    // sharp edge of the other kind. A pocket's floor bounds the mitre of two of its sides, which goes on beneath it, or where they lean over it, above it, as far
    // as the floor's own wall; the face the pocket is cut in doesn't, however far beneath it the mitre comes out
    private bool Ends(Face face, Shape corner)
    {
        foreach (Edge edge in face.AllEdges())
        {
            if (!edge.IsDegenerate && !Open.Contains(edge) && HasCorner(edge, corner) && Sides.GetValueOrDefault(edge, []) is [var one, var other] && !one.IsSame(other) && !Mitred(edge)
                && ChFi3d.DefineConnectType(edge, one, other, 1e-4, false) != TypeOfConcavity.Tangential)
            {
                return true;
            }
        }
        return false;
    }

    // Whether a point is on the far side of a face's edge from the face, by the face's plane at the edge's nearest point
    private static bool IsPast(Edge edge, Face face, Point3D at, Point3D p, double allowed)
    {
        if (Tool.Curve(edge, out double first, out double last) is not { } curve || !curve.TryProjectNearest(at, out var foot) || Normal(face, at) is not { } normal)
        {
            return true;
        }
        curve.D1(Math.Clamp(foot.Parameter, first, last), out _, out Vector3D along);
        Vector3D into = normal.Cross(along * (face.AllEdges().First(e => e.IsSame(edge)).Orientation == Orientation.Reversed ? -1 : 1));
        return !(into.Magnitude > 1e-12) || (p - at).Dot(into) <= allowed * into.Magnitude;
    }

    // Whether the walls of an edge's faces can have a mitre: apart from an opening's edges, only where two faces' walls come apart there, at a
    // hollow edge inwards and at one that stands out outwards
    private bool Mitred(Shape of)
    {
        if (!_mitred.TryGetValue(of, out bool mitred))
        {
            mitred = Open.Contains(of) || (Sides.GetValueOrDefault(of, []) switch
            {
                [var one, var other] when !one.IsSame(other) => ChFi3d.DefineConnectType((Edge)of, one, other, 1e-4, false) is var type && type != TypeOfConcavity.Tangential
                    && type != (distance < 0 ? TypeOfConcavity.Convex : TypeOfConcavity.Concave),
                { Count: < 3 } => false,
                _ => true,
            });
            _mitred.Add(of, mitred);
        }
        return mitred;
    }

    // Whether a point is behind no surface of the kept faces an edge or a corner is of: of a round face carried on straight in a
    // mitre, neither behind the face run on round nor behind it carried straight from that point
    private bool InFront(Point3D p, Shape of, Point3D from, double allowed)
    {
        foreach (Face face in Sides.GetValueOrDefault(of, []))
        {
            double along = Along(face, p) ?? double.PositiveInfinity;
            if (Normal(face, from) is { } normal)
            {
                along = Math.Max(along, (p - from).Dot(normal) * Math.Sign(distance));
            }
            if (along < -allowed)
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>How far a point is before a face's surface, run on, by its normal there; less than nothing behind it, and null where that isn't known.</summary>
    public static double? Before(Face face, Point3D p) =>
        Tool.Surface(face)!.TryProjectNearest(p, out var foot) && Normal(face, foot.Point) is { } normal ? (p - foot.Point).Dot(normal) : null;

    /// <summary>How far a point is before a face, straight out from the face at a point of it; behind it, less than 0.</summary>
    public static double? Before(Face face, Point3D from, Point3D p) => Normal(face, from) is { } normal ? (p - from).Dot(normal) : null;

    // How far a point is from a face's surface, run on, the way its wall goes: a round wall is carried on round its axis, not straight
    private double? Along(Face face, Point3D p) => Before(face, p) * Math.Sign(distance);

    // The least and the furthest a point is from the surfaces, the way the walls go, of the kept faces an edge or a corner is of. A
    // mitre carries a round wall on straight from its edge (decision 2893), so there the nearer of round and straight, from that point, counts
    private (double Least, double Most)? Slabs(Point3D p, Shape of, Point3D from) => Slabs(p, Sides.GetValueOrDefault(of, []), from);

    private (double Least, double Most)? Slabs(Point3D p, List<Face> faces, Point3D from)
    {
        double least = double.PositiveInfinity, most = double.NegativeInfinity;
        foreach (Face face in faces)
        {
            if (Along(face, p) is not { } along)
            {
                return null;
            }
            if (join != JoinKind.Arc && Normal(face, from) is { } normal)
            {
                along = Math.Min(along, (p - from).Dot(normal) * Math.Sign(distance));
            }
            (least, most) = (Math.Min(least, along), Math.Max(most, along));
        }
        return most >= least ? (least, most) : null;
    }

    // Whether a point is in the walls of all the faces, no further behind any than the least given: of a round face run on round, or straight from that point
    // (decision 2893). One of the two must have it by itself: beyond a neck between three rounds a point far behind one of them run on round is before it
    // run on straight, and in the wall by neither
    private bool InWalls(Point3D p, List<Face> faces, Point3D from, double least, double allowed)
    {
        foreach (Face face in faces)
        {
            if (Along(face, p) is not { } round)
            {
                return false;
            }
            double straight = Normal(face, from) is { } normal ? (p - from).Dot(normal) * Math.Sign(distance) : round;
            if (!(round >= least && round <= _asked + allowed || straight >= least && straight <= _asked + allowed))
            {
                return false;
            }
        }
        return true;
    }

    // How far from an edge or a corner its walls can meet: twice as far as any two of them do, or any one and an opening's surface,
    // for the corners, where three meet further off. Two that hardly turn from one another don't meet anywhere but beside it
    private double Meet(Point3D at, Shape of)
    {
        Vector3D[] walls = Normals(Sides), lids = Open.Contains(of) ? Normals(Lids) : [];
        double most = 1;
        for (int i = 0; i < walls.Length; i++)
        {
            for (int j = 0; j < i; j++)
            {
                most = Math.Max(most, 2 / Math.Max((walls[i] + walls[j]).Magnitude, Sliver));
            }
            foreach (Vector3D lid in lids)
            {
                double turn = walls[i].Cross(lid).Magnitude;
                // Kerf (decision 96151): at a hollow edge however little they turn, as the wall runs up to the opening's surface and ends there (Reaches)
                most = turn > (Hollows.ContainsKey(of) ? Shallow : Sliver) ? Math.Max(most, 1 / turn) : most;
            }
        }
        double furthest = 2 * most;
        // At a corner, exactly where any three of them meet, which can be further off than that where two run nearly along the third
        Vector3D[] all = [.. walls, .. lids];
        for (int i = 0; i < walls.Length; i++)
        {
            for (int j = i + 1; j < all.Length; j++)
            {
                for (int k = j + 1; k < all.Length; k++)
                {
                    double volume = all[i].Cross(all[j]).Dot(all[k]);
                    if (Math.Abs(volume) > Sliver * Sliver)
                    {
                        // Each wall's surface a thickness off, and each opening's where it is
                        Vector3D meet = all[j].Cross(all[k]) + all[k].Cross(all[i]) * (j < walls.Length ? 1 : 0) + all[i].Cross(all[j]) * (k < walls.Length ? 1 : 0);
                        furthest = Math.Max(furthest, meet.Magnitude / Math.Abs(volume));
                    }
                }
            }
        }
        return furthest * _asked;

        Vector3D[] Normals(Dictionary<Shape, List<Face>> faces) => [.. faces.GetValueOrDefault(of, []).Select(f => Normal(f, at)).OfType<Vector3D>()];
    }

    // A face's normal, out of the solid, one long
    internal static Vector3D? Normal(Face face, Point3D at)
    {
        if (!Tool.Surface(face)!.TryProjectNearest(at, out var foot))
        {
            return null;
        }
        FaceSurfaceAdaptor on = new(face, false);
        on.D1(foot.U, foot.V, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        if (!(normal.Magnitude > 1e-6))
        {
            // A sphere's pole, where a rounded corner touches the face beside it: the normal a little off it
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            on.D1(foot.U + 1e-4 * ((u0 + u1) / 2 - foot.U), foot.V + 1e-4 * ((v0 + v1) / 2 - foot.V), out _, out du, out dv);
            normal = du.Cross(dv);
        }
        return normal.Magnitude > 1e-12 ? normal / (face.Orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude) : null;
    }

    // The nearest point of an edge, with the corner it is, where it is one
    private static (Point3D At, Shape Corner)? Nearest(Shape edge, Point3D p) =>
        edge.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) && !found.Solutions.IsDefaultOrEmpty && found.Solutions[0] is var to
            ? (to.PointOnA, to.FeatureKindA == ClosestFeatureKind.Vertex ? to.FeatureA : default) : null;

    // The faces, of these, each edge and corner is of
    private static Dictionary<Shape, List<Face>> Around(IEnumerable<Face> faces)
    {
        var around = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        foreach (Face face in faces)
        {
            foreach (Shape of in face.AllEdges().Where(static e => !e.IsDegenerate).Select(static e => (Shape)e).Concat(face.AllVertices().Select(static v => (Shape)v)).Distinct(ShapeComparer.Same))
            {
                if (!around.TryGetValue(of, out List<Face>? list))
                {
                    around.Add(of, list = []);
                }
                list.Add(face);
            }
        }
        return around;
    }
}
