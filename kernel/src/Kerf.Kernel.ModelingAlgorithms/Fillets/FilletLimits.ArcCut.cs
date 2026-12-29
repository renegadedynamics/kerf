// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    /// <summary>
    /// A blend of convex arcs that end at cuts, as a shaft's rim at a flat, cut as the region the whole circle's blend takes: what blending the rim before
    /// making the cuts gives (decision 95502). ChFi3d leaves such an arc in a straight line, or caps its end where the contact doesn't reach the cut's face
    /// at all, and leaves material. Null where an arc ends at anything but cuts, where part of its circle isn't blended, or where the cut doesn't check out:
    /// it takes something outside the corner, as from a part that isn't round there, or opens a wall.
    /// </summary>
    // made: what ChFi3d built, whose blended edges have to be these arcs; null where it built nothing
    private static EngineOutcome? ArcsCut(Shape shape, ShapeWithHistory<Shape>? made, Asked blend) => Safely(() =>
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
        return CutArcs(shape, blended, [.. cuts]);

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

        // The lengths along the two faces, as they were asked for
        (double On1, double On2, double? Radius)? Sized(Edge arc, in Corner corner)
        {
            if (blend.ReachesOf is RoundKind { Options.SurfaceForm: FilletSurfaceForm.Rational } round && round.Edges.FirstOrDefault(e => e.Edge.IsSame(arc)) is { Varies: false, Radius: > 0 } fillet)
            {
                double on = fillet.Radius * corner.ContactPerRadius;
                return (on, on, fillet.Radius);
            }
            if (blend.ReachesOf is not ChamferKind { Options.Mode: ChamferMode.ByDistances } chamfers || chamfers.Edges.FirstOrDefault(e => e.Edge.IsSame(arc)) is not { Distance: > 0 } spec)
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

    // Passed by every check a blend of these edges is
    private static Result<ShapeWithHistory<Shape>>? InItsPlace(Shape shape, ShapeWithHistory<Shape>? made, Asked blend) =>
        ArcsCut(shape, made, blend) is { } region && blend.Finish(region) is { IsSuccess: true } right && PastArcEnd(shape, right.Value, blend) is null ? right : default(Result<ShapeWithHistory<Shape>>?);

    // The shape less the turned tools, held to what they take, as CutWith's are. Two tools that overlap would be two blends that do, which isn't one cut
    private static EngineOutcome? CutArcs(Shape shape, Edge[] arcs, Cutter[] cuts)
    {
        Shape[] tools = [.. cuts.Select(static c => c.Tool())];
        var cut = new EngineCut();
        if (Boolean(cut, shape, tools, out History? made) is not { } result || result.AllSolids().Length != 1 || InCommon() is not { } taken
            || !InsideCorners(taken, cuts) || !Apart() || !EachOnAnArc() || Opens(shape, taken, cuts) || !StandsOnBoth())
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
