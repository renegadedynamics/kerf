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
    private static EngineOutcome? ArcsCut(Shape shape, ShapeWithHistory<Shape> made, Asked blend) => Safely(() =>
    {
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        Edge[] all = [.. shape.AllEdges().Where(static e => !Tool.Degenerated(e))];
        Edge[] blended = [.. all.Where(e => made.History.Generated(e).Any(static g => g.Type == ShapeKind.Face))];
        if (blended.Length == 0 || !AreArcs(blended) || !blend.Edges.All(e => blended.Any(b => b.IsSame(e))))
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

    // The shape less the turned tools, held to what they take, as CutWith's are. Two tools that overlap would be two blends that do, which isn't one cut
    private static EngineOutcome? CutArcs(Shape shape, Edge[] arcs, Cutter[] cuts)
    {
        Shape[] tools = [.. cuts.Select(static c => c.Tool())];
        if (Boolean(new EngineCut(), shape, tools, out History? made) is not { } result || result.AllSolids().Length != 1 || Boolean(new EngineCommon(), shape, tools, out _) is not { } taken
            || !InsideCorners(taken, cuts) || !EachOnAnArc() || Opens(shape, taken, cuts))
        {
            return null;
        }
        double volume = Integral.Volume(taken);
        if (cuts.Length > 1 && !(Math.Abs(tools.Sum(t => Boolean(new EngineCommon(), shape, [t], out _) is { } one ? Integral.Volume(one) : double.NaN) - volume) <= 1e-6 * volume))
        {
            return null;
        }
        return Checked(shape, result.AllSolids()[0], made ?? new History(), -volume, null,
                       [.. arcs.Select(a => ((Shape)a, (Func<Face, bool>)(f => cuts.Any(c => SameCircle(c.Rim!.Value, new EdgeCurveAdaptor(a).Circle()) && c.IsNewFace(f)))))], ownSize: true);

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
