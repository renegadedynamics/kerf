// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    // Up to how many arcs what is left of a cut between holes and slots is asked about: more take seconds
    private const int FewArcs = 8;

    /// <summary>
    /// A blend of convex arcs that end at cuts, as a shaft's rim at a flat, cut as the region the whole circle's blend takes: what blending the rim before
    /// making the cuts gives (decision 95502). ChFi3d leaves such an arc in a straight line, or caps its end where the contact doesn't reach the cut's face
    /// at all, and leaves material. Null where an arc ends at anything but cuts, where part of its circle isn't blended, or where the cut doesn't check out:
    /// it takes something outside the corner, as from a part that isn't round there, or opens a wall.
    /// </summary>
    // made: what ChFi3d built, whose blended edges have to be these arcs; null where it built nothing. notPast: given where it is only for a contact that doesn't come to a cut's own edge, and told of one that does.
    // tooLarge: whether the size is over the most that fits
    private static EngineOutcome? ArcsCut(Shape shape, ShapeWithHistory<Shape>? made, Asked blend, Action? notPast = null, Func<bool>? tooLarge = null) => Safely(() =>
    {
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        Edge[] all = [.. shape.AllEdges().Where(static e => !Tool.Degenerated(e))];
        if (!AreArcs(blend.Edges))
        {
            return null;
        }
        Edge[] blended = OnTheirCircles();
        if (made is not null && !all.All(e => made.History.Generated(e).Any(static g => g.Type == ShapeKind.Face) == blended.Any(b => b.IsSame(e))))
        {
            return null;
        }
        var cuts = new List<Cutter>();
        foreach (Edge arc in blend.Edges)
        {
            Cancellation.ThrowIfRequested();
            Circle3D rim = new EdgeCurveAdaptor(arc).Circle();
            if (ReadRim(neighbours, arc, arc: true) is not { IsConvex: true } corner || Sized(arc, corner) is not { } sizes)
            {
                return null;
            }
            int known = cuts.FindIndex(c => SameCircle(c.Rim!.Value, rim));
            if (known < 0)
            {
                cuts.Add(new Cutter(corner, sizes.On1, sizes.On2, sizes.Radius, rim));
            }
            else if (!SameSection(cuts[known], new Cutter(corner, sizes.On1, sizes.On2, sizes.Radius, rim)))
            {
                return null;
            }
        }

        // Each gap between the arcs, with how much of the blend's reach it is deep: past one ChFi3d finds no cut to stop at
        bool ribbed = false;
        HashSet<Shape>? hollows = null;
        Face[]? walls = null;
        NotchEnds? notches = null;
        var ends = new HashSet<Shape>(blended.SelectMany(static a => a.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        (Cutter Cut, Point3D Middle, double Deep)[] gaps = [.. blended.SelectMany(a => GapsAfter(a, cuts.Find(c => SameCircle(c.Rim!.Value, new EdgeCurveAdaptor(a).Circle()))))];
        if (notPast is not null && gaps.All(static g => g.Deep > 1))
        {
            notPast();
            return null;
        }
        // A rib that stands on a cut would lose its own corner, which wasn't asked for (Wrong): on a gear with a flat across it that took 10 s to find
        if (ribbed)
        {
            return null;
        }
        // One that leaves nothing of a face beside an arc isn't cut (StandsOnBoth), and the tool's edge is on the face's own, where far out their intersection can take over 20 s
        if (blended.Any(a => neighbours.Faces(a).Any(f => UsedUp(f, cuts.Find(c => SameCircle(c.Rim!.Value, new EdgeCurveAdaptor(a).Circle()))))) || tooLarge?.Invoke() == true)
        {
            return null;
        }

        // All of each circle that is there is blended, and it ends at cuts alone: a wall, or a face it runs into smoothly, isn't one
        foreach (Edge edge in all)
        {
            bool own = blended.Any(b => b.IsSame(edge));
            var curve = new EdgeCurveAdaptor(edge);
            if (curve.GetType() == CurveKind.Circle && cuts.Exists(c => SameCircle(c.Rim!.Value, curve.Circle())) != own)
            {
                return null;
            }
            if (own && edge.AllVertices().SelectMany(v => neighbours.Edges(v)).Any(e => !blended.Any(b => b.IsSame(e)) && !IsSeam(neighbours, e) && Turn(neighbours, e) >= 0))
            {
                return null;
            }
        }
        return CutArcs(shape, blended, [.. cuts.Select(c => gaps.Where(g => g.Cut == c && g.Deep > 1).ToArray() is { Length: > 0 } own ? TurnedTo(c, own.MaxBy(static g => g.Deep).Middle) : c)]);

        // The gap at each end of an arc, to the next arc of the circle: the outline of the cut on each face beside the arc, followed from the one to the other
        IEnumerable<(Cutter Cut, Point3D Middle, double Deep)> GapsAfter(Edge arc, Cutter cut)
        {
            Circle3D rim = cut.Rim!.Value;
            var curve = new EdgeCurveAdaptor(arc);
            Point3D inside = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            foreach (Vertex end in arc.AllVertices())
            {
                double deep = double.PositiveInfinity;
                double half = double.PositiveInfinity;
                foreach (Face face in neighbours.Faces(arc))
                {
                    if (Follow(end, face, rim) is not { } outline)
                    {
                        continue;
                    }
                    double contact = ContactOnSame(cut, face) - 10 * Tolerance;
                    deep = Math.Min(deep, outline.Deep / contact);
                    ribbed = ribbed || HasRib(outline.Along, face, contact);
                    // The outline of a wall under the arc comes back at the arc's own other end, further round than the next arc is
                    if (outline.Last is { } last && Half(rim, Tool.Pnt(end), Tool.Pnt(last), inside) is var turn && Math.Abs(turn) < Math.Abs(half))
                    {
                        half = turn;
                    }
                }
                if (double.IsFinite(deep))
                {
                    yield return (cut, double.IsFinite(half) ? rim.Origin.Translated(new Vector3D(rim.Origin, Tool.Pnt(end)).Rotated(rim.Axis, half)) : cut.Corner.Start, deep);
                }
            }
        }

        // A flat face round a bore that ends no further from the arc than the blend does. Not one inside its rim, whose middle is further than its edges are
        bool UsedUp(Face face, Cutter cut)
        {
            Circle3D rim = cut.Rim!.Value;
            Side side = OneGround(neighbours, face, cut.Corner.One.Face) ? cut.Corner.One : cut.Corner.Two;
            return new FaceSurfaceAdaptor(face).GetType() == SurfaceKind.Plane && new Vector3D(side.Inward).Dot(new Vector3D(rim.Origin, cut.Corner.Start)) > 0
                && face.AllEdges().Where(static e => !Tool.Degenerated(e)).All(e => FromRim(e, rim).Most <= ContactOnSame(cut, face) + (10 * Tolerance));
        }

        // How near an edge comes to a circle, and how far it goes from it
        static (double Least, double Most) FromRim(Edge edge, Circle3D rim)
        {
            Vector3D axis = new(rim.Axis.Direction);
            double[] far = [.. Nine(new EdgeCurveAdaptor(edge)).Select(p =>
            {
                Vector3D off = new(rim.Origin, p);
                double height = off.Dot(axis);
                return Math.Sqrt((height * height) + Math.Pow((off - (axis * height)).Magnitude - rim.Radius, 2));
            })];
            return (far.Min(), far.Max());
        }

        // Whether the cut's outline comes back within reach on a face of its own, no arc's end on it, between places a hundredth of the contact further from the arc: what stands on
        // the cut there, as a rib or a tooth cut short by a flat. A hole or a slot in a flat goes only further, and what several leave of the flat between them is the cut's own, as
        // it is to Wrong
        bool HasRib(List<(Edge Edge, double Least, double Most)> along, Face face, double contact)
        {
            double margin = 0.01 * contact;
            for (int i = 1; i < along.Count - 1; i++)
            {
                (Edge edge, double least, double most) = along[i];
                if (least < contact - margin && along.Take(i).Any(o => o.Most > most + margin) && along.Skip(i + 1).Any(o => o.Most > most + margin)
                    && neighbours.Faces(edge).Any(f => !f.IsSame(face) && !f.AllEdges().Any(e => e.AllVertices().Any(v => ends.Contains(v))) && !OfTheCut(f, edge)))
                {
                    return true;
                }
            }
            return false;
        }

        bool OfTheCut(Face face, Edge edge)
        {
            // Of a gear's many arcs the tool is dear, and Wrong turned it down for the teeth a flat cuts short
            if (blended.Length > FewArcs)
            {
                return false;
            }
            // In the surface of a wall an arc ends at, it isn't past that wall
            walls ??= [.. ends.SelectMany(v => neighbours.Edges(ShapeCasts.Vertex(v))).SelectMany(e => neighbours.Faces(e)).Where(f => f.AllVertices().Any(v => ends.Contains(v)) && !blended.Any(a => neighbours.Faces(a).Any(b => b.IsSame(f))))
                .DistinctBy(static f => (Shape)f, ShapeHasher.Instance)];
            if (walls.Any(w => OneGround(neighbours, w, face)))
            {
                return true;
            }
            Tool.Range(edge, out double first, out double last);
            return (hollows ??= HollowsBeside(shape, blend.Edges)).Contains(face)
                || InANotch(notches ??= new NotchEnds(shape, ShapeHistory.Empty, neighbours, [.. blended.Select(a => WedgeOf(neighbours, a))]), neighbours, face, new EdgeCurveAdaptor(edge).Value((first + last) / 2));
        }

        // How far from the arc, on its face, the cut's outline goes before it comes to an arc again, and where that is; null where nothing but an arc goes on from the end
        (double Deep, Vertex? Last, List<(Edge Edge, double Least, double Most)> Along)? Follow(Vertex from, Face face, Circle3D rim)
        {
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            double deep = 0;
            var along = new List<(Edge, double, double)>();
            Vertex at = from;
            while (neighbours.Edges(at).Where(e => !blended.Any(b => b.IsSame(e)) && !IsSeam(neighbours, e) && !seen.Contains(e) && neighbours.Faces(e).Any(f => f.IsSame(face)))
                .Select(static e => (Edge?)e).FirstOrDefault() is { } next)
            {
                seen.Add(next);
                (double least, double most) = FromRim(next, rim);
                along.Add((next, least, most));
                deep = Math.Max(deep, most);
                Vertex here = at;
                if (next.AllVertices().Where(v => !v.IsSame(here)).Select(static v => (Vertex?)v).FirstOrDefault() is not { } other)
                {
                    break;
                }
                at = other;
                if (neighbours.Edges(at).Any(e => blended.Any(b => b.IsSame(e))))
                {
                    return (deep, at, along);
                }
            }
            return seen.Count == 0 ? null : (deep, null, along);
        }

        // The angle halfway round the circle from one point to another, on the side a third isn't
        static double Half(Circle3D rim, Point3D from, Point3D to, Point3D apart)
        {
            double Turned(Point3D p) => (new Vector3D(rim.Origin, from).SignedAngleRadiansTo(new Vector3D(rim.Origin, p), new Vector3D(rim.Axis.Direction)) + 2 * Math.PI) % (2 * Math.PI);
            double all = from.DistanceTo(to) <= Tolerance ? 2 * Math.PI : Turned(to);
            return Turned(apart) < all ? (all - 2 * Math.PI) / 2 : all / 2;
        }

        // The same cutter with its section at another point of the circle, which is where the turned tool has its seam: in a gap the new face stops at, it has none. A face that goes
        // all the way round needs one, and it stays at an arc's end, where it splits no other edge
        static Cutter TurnedTo(Cutter cut, Point3D at)
        {
            Circle3D rim = cut.Rim!.Value;
            double turn = new Vector3D(rim.Origin, cut.Corner.Start).SignedAngleRadiansTo(new Vector3D(rim.Origin, at), new Vector3D(rim.Axis.Direction));
            Side Turned(Side side) => side with { Normal = new Direction3D(new Vector3D(side.Normal).Rotated(rim.Axis, turn)), Inward = new Direction3D(new Vector3D(side.Inward).Rotated(rim.Axis, turn)) };
            return cut with { Corner = cut.Corner with { Start = at, End = at, One = Turned(cut.Corner.One), Two = Turned(cut.Corner.Two) } };
        }

        // The arc's face may be another of the circle's than the one the lengths were read on, in the same surface
        double ContactOnSame(Cutter cut, Face face) => OneGround(neighbours, face, cut.Corner.One.Face) ? cut.On1 : cut.On2;

        // The arcs asked for, and those that go on from them round the same circle, as over a seam, which a blend takes with them
        Edge[] OnTheirCircles()
        {
            var chain = new List<Edge>(blend.Edges);
            for (int i = 0; i < chain.Count; i++)
            {
                Circle3D circle = new EdgeCurveAdaptor(chain[i]).Circle();
                chain.AddRange(chain[i].AllVertices().SelectMany(v => neighbours.Edges(v)).Where(e => !chain.Exists(c => c.IsSame(e)) && AreArcs([e]) && SameCircle(circle, new EdgeCurveAdaptor(e).Circle()))
                    .DistinctBy(static e => (Shape)e, ShapeHasher.Instance).ToArray());
            }
            return [.. chain];
        }

        // The lengths along the two faces, as they were asked for; null for an arc given twice with two sizes, of which ChFi3d takes one
        (double On1, double On2, double? Radius)? Sized(Edge arc, in Corner corner)
        {
            if (blend.ReachesOf is RoundKind { Options.SurfaceForm: FilletSurfaceForm.Rational } round && round.Edges.Where(e => e.Edge.IsSame(arc)).DistinctBy(static e => e.Radius).ToArray() is [{ Varies: false, Radius: > 0 } fillet])
            {
                double on = fillet.Radius * corner.ContactPerRadius;
                return (on, on, fillet.Radius);
            }
            if (blend.ReachesOf is not ChamferKind { Options.Mode: ChamferMode.ByDistances } chamfers || chamfers.Edges.Where(e => e.Edge.IsSame(arc)).DistinctBy(static e => (e.Distance, e.SecondDistance, e.Angle, e.ReferenceFace)).ToArray() is not [{ Distance: > 0 } spec])
            {
                return null;
            }
            double second = spec.SecondDistance ?? spec.Distance;
            if (spec.Angle?.Radians is { } angle)
            {
                if (corner.Angle + angle >= Math.PI - 1e-9)
                {
                    return null;
                }
                second = spec.Distance * Math.Sin(angle) / Math.Sin(corner.Angle + angle);
            }
            return corner.One.Face.IsSame(spec.ReferenceFace ?? FilletOperations.FirstFaceOf(shape, arc)) ? (spec.Distance, second, null) : (second, spec.Distance, null);
        }
    });

    /// <summary>The same where nothing was built, so that the sizes that build have no gap in them: the failure as it is where the region isn't the answer either.</summary>
    public static Result<ShapeWithHistory<Shape>> OrArcsCut(Shape shape, Asked blend, Result<ShapeWithHistory<Shape>> done)
    {
        // A size said not to fit doesn't
        if (done.IsSuccess || !AreArcs(blend.Edges) || done.Diagnostics.Any(static d => d.Code == FilletDiagnostics.TooLarge || d.Code == FilletDiagnostics.WorkLimitReached || d.Code == FilletDiagnostics.NotRounded))
        {
            return done;
        }
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        return InItsPlace(shape, null, blend) ?? done;
    }

    /// <summary>The same before ChFi3d is asked, where a contact is past a cut's own edge at an arc's end: ChFi3d leaves such an arc in a straight line or fails, and can take
    /// seconds over it. Null where the region isn't the answer, or <paramref name="tooLarge"/> says no such size fits, asked only of an arc past its cut; <paramref name="tried"/> says it was looked for, and needn't be again.</summary>
    public static Result<ShapeWithHistory<Shape>>? ArcsFirst(Shape shape, Asked blend, Func<bool> tooLarge, out bool tried)
    {
        tried = false;
        if (!AreArcs(blend.Edges))
        {
            return null;
        }
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        bool looked = true;
        Result<ShapeWithHistory<Shape>>? region = InItsPlace(shape, null, blend, () => looked = false, tooLarge);
        tried = looked;
        return region;
    }

    // Passed by every check a blend of these edges is, what it may take past an arc's end among them: a rib or a key that stands on a cut, flush with a face beside the
    // arc, has a corner of its own there, which wasn't asked for
    private static Result<ShapeWithHistory<Shape>>? InItsPlace(Shape shape, ShapeWithHistory<Shape>? made, Asked blend, Action? notPast = null, Func<bool>? tooLarge = null)
    {
        try
        {
            return ArcsCut(shape, made, blend, notPast, tooLarge) is { } region && blend.Finish(region) is { IsSuccess: true } right && PastArcEnd(shape, right.Value, blend) is null
                && Wrong(shape, right.Value, blend with { Hollowed = HollowsBeside(shape, blend.Edges) }, region: true, rebuilt: false, new HashSet<Shape>(ShapeHasher.Instance), out Diagnostic? over) is null && over is null
                ? right : default(Result<ShapeWithHistory<Shape>>?);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            // One that couldn't be checked isn't given
            return null;
        }
    }

    // The faces of what is hollowed out beside the edges: a pocket in a face beside them, its walls and floor, and the floor of a cut an arc ends at, as of a flat that isn't as
    // long as the shaft. The region goes with them whatever it takes of them, as what it leaves is the blend with the hollow made after, and of a pocket in a whole rim ChFi3d
    // leaves the same. No further than a pocket's floor, where something else may stand. A cut's floor has nothing round it but the cut's walls, which rise from it, and the
    // faces beside the arcs: a rib or a key on a cut has sides of its own
    private static HashSet<Shape> HollowsBeside(Shape shape, Edge[] edges)
    {
        var neighbours = new Neighbours(shape);
        var beside = new HashSet<Shape>(edges.SelectMany(e => neighbours.Faces(e)).Select(static f => (Shape)f), ShapeHasher.Instance);
        var ends = new HashSet<Shape>(edges.SelectMany(static e => e.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        var found = new HashSet<Shape>(ShapeHasher.Instance);
        // Not a bore's own mouth, whose arcs are the ones blended: its cuts' walls are asked
        foreach (Wire mouth in beside.Select(static f => ShapeCasts.Face(f)).SelectMany(InnerWires).Where(w => w.AllEdges().All(e => Turn(neighbours, e) < 0 && !e.AllVertices().Any(v => ends.Contains(v)))))
        {
            foreach (Face wall in mouth.AllEdges().SelectMany(e => neighbours.Faces(e)).Where(f => !beside.Contains(f)))
            {
                found.Add(wall);
                found.UnionWith(Next(wall).Select(static f => (Shape)f));
            }
        }
        foreach (Face floor in ends.SelectMany(v => neighbours.Edges(ShapeCasts.Vertex(v))).SelectMany(e => neighbours.Faces(e)).Where(f => !beside.Contains(f)).SelectMany(Next).Where(f => !found.Contains(f)))
        {
            if (floor.AllEdges().All(e => IsSeam(neighbours, e) || (neighbours.Faces(e).Any(f => beside.Contains(f)) ? Turn(neighbours, e) < 0 : Turn(neighbours, e) > 0)))
            {
                found.Add(floor);
            }
        }
        return found;

        IEnumerable<Face> Next(Face face) => neighbours.Edges(face).SelectMany(e => neighbours.Faces(e)).Where(f => !f.IsSame(face) && !beside.Contains(f));
    }

    // The shape less the turned tools, held to what they take, as CutWith's are. Two tools that overlap would be two blends that do, which isn't one cut
    private static EngineOutcome? CutArcs(Shape shape, Edge[] arcs, Cutter[] cuts)
    {
        Shape[] tools = [.. cuts.Select(static c => c.Tool())];
        var cut = new EngineCut();
        if (Boolean(cut, shape, tools, out History? made) is not { } result || result.AllSolids().Length != 1 || InCommon() is not { } taken
            || !InsideCorners(taken, cuts) || !Apart() || !EachOnAnArc() || Opens(shape, taken, cuts) || !StandsOnBoth() || !AsAsked())
        {
            return null;
        }
        double volume = Integral.Volume(taken);
        return Checked(shape, result.AllSolids()[0], made ?? new History(), -volume, null,
                       [.. arcs.Select(a => ((Shape)a, (Func<Face, bool>)(f => cuts.Any(c => SameCircle(c.Rim!.Value, new EdgeCurveAdaptor(a).Circle()) && c.IsNewFace(f)))))], ownSize: true, finely: () => -Integral.FineVolume(taken));

        // On the cut's own intersection, most of the time a Boolean takes; one built twice on can fail where the hole's wall touches the tool, and is made afresh
        Shape? InCommon() => (cut.DSFiller() is { } met ? Boolean(new EngineCommon(met), shape, tools, out _) : null) ?? Boolean(new EngineCommon(), shape, tools, out _);

        // Not by volumes that add up: those of rounds are worked out too roughly for that
        bool Apart() => tools.Index().All(t => tools.Take(t.Index).All(other => Boolean(new EngineCommon(), t.Item, [other], out _) is { } common
            && (common.AllSolids().Length == 0 || Integral.Volume(common) <= 2 * Tolerance * Integral.Area(common))));

        // Some of each face beside the arcs is left with the blend standing on it: one wider than the face is another matter, and refused or warned of as such
        bool StandsOnBoth()
        {
            var edges = new HashSet<Shape>(result.AllFaces().Where(f => cuts.Any(c => c.IsNewFace(f))).SelectMany(static f => f.AllEdges()).Select(static e => (Shape)e), ShapeHasher.Instance);
            return cuts.All(c => new[] { c.Corner.One.Face, c.Corner.Two.Face }.All(f =>
                made?.IsRemoved(f) != true && (made?.Modified(f) is { Count: > 0 } left ? left : [f]).Any(g => g.Type == ShapeKind.Face && ShapeCasts.Face(g).AllEdges().Any(e => edges.Contains(e)))));
        }

        // The result asked for itself, at points either side of the new face beside each arc: the Booleans say the same of each other where both have lost a tool, or an arc's
        // piece of it, as a turned part far out has had. The volumes then differ by nothing, and nothing was taken
        bool AsAsked()
        {
            double near = Math.Max(Tolerance, 10 * Precision.Confusion());
            var before = new Kerf.Engine.Classification.SolidClassifier(shape);
            var after = new Kerf.Engine.Classification.SolidClassifier(result);
            foreach (Edge arc in arcs)
            {
                Cancellation.ThrowIfRequested();
                var curve = new EdgeCurveAdaptor(arc);
                Cutter cut = cuts.First(c => SameCircle(c.Rim!.Value, curve.Circle()));
                Circle3D rim = cut.Rim!.Value;
                Vector3D axis = new(rim.Axis.Direction);
                Point3D start = cut.Corner.Start;
                Vector3D one = new(start, cut.Contact1(start)), two = new(start, cut.Contact2(start)), middle = (one + two) / 2;
                if (cut.Radius is { } r)
                {
                    Vector3D towards = new(cut.BallCentre, start);
                    middle = new Vector3D(start, cut.BallCentre) + towards * (r / towards.Magnitude);
                }
                foreach (double along in new[] { 0.1, 0.5, 0.9 })
                {
                    Vector3D outward = new Vector3D(rim.Origin, curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * along)) / rim.Radius;
                    foreach ((Vector3D from, bool goes) in new[] { (middle * 0.5, true), (middle * 0.9, true), (middle * 1.1, false), (one * 1.02 + two * 0.02, false), (one * 0.02 + two * 1.02, false) })
                    {
                        // Turned about the axis from the section the lengths are in to the arc's
                        Vector3D from0 = new Vector3D(rim.Origin, start) + from;
                        double height = from0.Dot(axis), across = from0.Dot(new Vector3D(rim.Origin, start)) / rim.Radius;
                        Point3D at = rim.Origin.Translated(axis * height + outward * across);
                        Containment was = State(before, at), now = State(after, at);
                        if (!goes && cuts.Length > 1)
                        {
                            continue; // it may be another's
                        }
                        if (was != Containment.On && now != Containment.On && now != (goes ? Containment.Out : was))
                        {
                            return false;
                        }
                    }
                }
            }
            return true;

            Containment State(Kerf.Engine.Classification.SolidClassifier classifier, Point3D at)
            {
                classifier.Perform(at, near);
                return classifier.State();
            }
        }

        // Every piece taken has an arc on it: a tool that reaches across a gap takes a piece no arc is on
        bool EachOnAnArc()
        {
            Point3D[] middles = [.. arcs.Select(static a => new EdgeCurveAdaptor(a)).Select(static c => c.Value((c.FirstParameter() + c.LastParameter()) / 2))];
            foreach (Shape solid in taken.AllSolids())
            {
                Cancellation.ThrowIfRequested();
                var classifier = new Kerf.Engine.Classification.SolidClassifier(solid);
                if (!middles.Any(p =>
                {
                    classifier.Perform(p, Math.Max(Tolerance, 10 * Precision.Confusion()));
                    return classifier.State() != Containment.Out;
                }))
                {
                    return false;
                }
            }
            return true;
        }
    }

    private static bool SameCircle(in Circle3D one, in Circle3D two) => one.Origin.DistanceTo(two.Origin) <= Tolerance && Math.Abs(one.Radius - two.Radius) <= Tolerance
        && Math.Abs(one.Axis.Direction.Dot(two.Axis.Direction)) >= 1 - 1e-9;

    // Whether two arcs of one circle have the same blend: the contacts as far along the axis and across it
    private static bool SameSection(in Cutter one, in Cutter two)
    {
        (double, double)[] a = Contacts(one), b = Contacts(two);
        return (Near(a[0], b[0]) && Near(a[1], b[1])) || (Near(a[0], b[1]) && Near(a[1], b[0]));

        static bool Near((double Along, double Across) p, (double Along, double Across) q) => Math.Abs(p.Along - q.Along) <= Tolerance && Math.Abs(p.Across - q.Across) <= Tolerance;
    }

    private static (double, double)[] Contacts(Cutter cut)
    {
        Circle3D rim = cut.Rim!.Value;
        Vector3D axis = new(rim.Axis.Direction);
        return [.. new[] { cut.Contact1(cut.Corner.Start), cut.Contact2(cut.Corner.Start) }.Select(p => (new Vector3D(rim.Origin, p).Dot(axis), new Line3D(rim.Axis).DistanceTo(p)))];
    }
}
