// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

// The foot of a round boss on a flat that isn't wide enough for it (lane RCF; decision 88704), as a boss in the middle of a bar as wide as the
// boss: the foot is arcs, whose round or chamfer runs off the flat before the arc ends. What is added is the whole circle's, turned, in common with
// what stands over the flat: each wall at the flat's edge carried straight up, as a round is ended at a face. ChFi3d ends one such arc right
// where the side is tangent to the boss, and not two that meet there, nor one whose contact leaves the flat past the first edge of its chain.
internal static partial class FilletLimits
{
    // Counted for the tests: results built this way
    internal static long s_feetBuilt;

    /// <summary>The round on arcs at the feet of round walls on flats. Null where they aren't all such, or it can't be proved.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="specs">What was asked.</param>
    /// <param name="options">How.</param>
    /// <param name="chain">Every edge rounded: those asked for and those that run on smoothly from them.</param>
    public static EngineOutcome? Feet(Shape shape, IReadOnlyList<Edge> chain, EdgeFillet[] specs, FilletOptions options) =>
        options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(s => s.Varies || s.Radius != specs[0].Radius) ? null
            : Safely(() => BuildFeet(shape, chain, corner => new Cutter(corner, specs[0].Radius * corner.ContactPerRadius, specs[0].Radius * corner.ContactPerRadius, specs[0].Radius)));

    /// <summary>The chamfer there, of one length on both faces.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="chain">Every edge chamfered.</param>
    /// <param name="specs">What was asked.</param>
    /// <param name="options">How.</param>
    public static EngineOutcome? Feet(Shape shape, IReadOnlyList<Edge> chain, EdgeChamfer[] specs, ChamferOptions options)
    {
        double d = specs[0].Distance;
        return options.Mode != ChamferMode.ByDistances || specs.Any(s => s.Angle?.Radians is not null || s.Distance != d || (s.SecondDistance ?? d) != d) ? null
            : Safely(() => BuildFeet(shape, chain, corner => new Cutter(corner, d, d, null)));
    }

    /// <summary>Whether every edge is an arc of a circle with two ends, as those are.</summary>
    public static bool AreArcs(IReadOnlyList<Edge> chain) =>
        chain.Count > 0 && chain.All(static e => !Tool.Degenerated(e) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && e.AllVertices().Length == 2);

    // Or a whole circle, whose one vertex is where the flat's edge touches it (decision 88716)
    private static bool AreFeet(IReadOnlyList<Edge> chain) =>
        chain.Count > 0 && chain.All(static e => !Tool.Degenerated(e) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && e.AllVertices().Length is 1 or 2);

    /// <summary>Whether one of the edges is a whole circle whose one vertex is on another edge of the flat it stands on, as the foot of a boss that
    /// touches a wall at the boss's seam: ChFi3d can't read the ends of a round there (decision 88716).</summary>
    public static bool ClosedAtTouch(Shape shape, IReadOnlyList<Edge> chain)
    {
        if (!chain.Any(static e => !Tool.Degenerated(e) && WholeCircle(e, new EdgeCurveAdaptor(e))))
        {
            return false;
        }
        var neighbours = new Neighbours(shape);
        return chain.Any(e => WholeCircle(e, new EdgeCurveAdaptor(e)) && e.AllVertices().Any(v => neighbours.Faces(v).Count > neighbours.Faces(e).Count));
    }

    private static EngineOutcome? BuildFeet(Shape shape, IReadOnlyList<Edge> chain, Func<Corner, Cutter> cutter)
    {
        if (!AreFeet(chain) || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var feet = new List<(Cutter Cutter, Face Flat, List<Edge> Arcs)>();
        foreach (Edge arc in chain)
        {
            Cancellation.ThrowIfRequested();
            if (ReadRim(neighbours, arc, arc: arc.AllVertices().Length == 2) is not { IsConvex: false } corner)
            {
                return null;
            }
            Circle3D circle = new EdgeCurveAdaptor(arc).Circle();
            bool planeIsOne = neighbours.Normal(corner.One.Face) is not null;
            Face flat = planeIsOne ? corner.One.Face : corner.Two.Face;
            if (planeIsOne == (neighbours.Normal(corner.Two.Face) is not null))
            {
                return null;
            }
            int same = feet.FindIndex(f => f.Flat.IsSame(flat) && f.Cutter.Rim!.Value.Origin.DistanceTo(circle.Origin) <= Tolerance
                                           && Math.Abs(f.Cutter.Rim.Value.Radius - circle.Radius) <= Tolerance);
            if (same >= 0)
            {
                feet[same].Arcs.Add(arc);
                continue;
            }
            feet.Add((cutter(corner) with { Rim = circle }, flat, [arc]));
        }

        var tools = new List<Shape>();
        double volume = 0, area = 0, around = 0;
        foreach ((Cutter cut, Face flat, List<Edge> arcs) in feet)
        {
            Circle3D rim = cut.Rim!.Value;
            bool flatIsOne = cut.Corner.One.Face.IsSame(flat);
            Side on = flatIsOne ? cut.Corner.One : cut.Corner.Two, up = flatIsOne ? cut.Corner.Two : cut.Corner.One;
            Vector3D upright = new(on.Normal);

            // The flat's walls within reach stand square to it; how they stand, the areas tell after
            double reach = Math.Max(rim.Radius, rim.Radius + (flatIsOne ? cut.On1 : cut.On2)) + Tolerance;
            Vertex centre = new MakeVertex(rim.Origin).Vertex();
            bool inwards = new Vector3D(cut.Corner.Start, rim.Origin).Dot(new Vector3D(on.Inward)) > 0;
            foreach (Edge edge in neighbours.Edges(flat))
            {
                if (arcs.Any(a => a.IsSame(edge)) || Tool.Degenerated(edge))
                {
                    continue;
                }
                if (!MeasureOperations.Distance(edge, centre).TryGetValue(out var off))
                {
                    return null;
                }
                if (off.Value > reach)
                {
                    continue;
                }
                if (neighbours.Faces(edge).FirstOrDefault(f => !f.IsSame(flat)) is not { IsDefault: false } wall)
                {
                    return null;
                }
                // Beside a whole circle only what touches it: a flat narrower than what is asked for is too narrow, as anywhere (decision 88716)
                if (arcs.Any(static a => a.AllVertices().Length == 1) && (off.Value > rim.Radius + 10 * Tolerance || inwards))
                {
                    return null;
                }
                Tool.Range(edge, out double a, out double b);
                for (int i = 0; i <= 4; i++)
                {
                    Vector3D normal = OutwardAt(wall, edge, a + (b - a) * i / 4);
                    if (normal.Magnitude < 1e-12 || Math.Abs(normal.Dot(upright)) > 1e-9 * normal.Magnitude)
                    {
                        return null;
                    }
                }
            }

            double height = (cut.Radius is { } r ? r * cut.Corner.ContactPerRadius : flatIsOne ? cut.On2 : cut.On1) * Math.Abs(new Vector3D(up.Inward).Dot(upright));
            Shape over = new ApiMakePrism(flat, upright * (2 * height)).Shape();
            if (Boolean(new EngineCommon(), cut.Tool(), [over], out _) is not { } common || common.AllSolids() is not { Length: > 0 } pieces)
            {
                return null;
            }

            // Each piece stands on an arc asked for; those that don't are of the rest of the circle. None on both
            var kept = new List<Shape>();
            foreach (Solid piece in pieces)
            {
                bool stands = arcs.Any(a => OnShape(piece, a));
                if (stands == neighbours.Edges(flat).Any(e => !arcs.Any(a => a.IsSame(e)) && OnCircle(e, rim) && OnShape(piece, e)))
                {
                    if (stands)
                    {
                        return null;
                    }
                    continue;
                }
                if (stands)
                {
                    kept.Add(piece);
                }
            }
            if (kept.Count == 0)
            {
                return null;
            }
            foreach (Shape piece in kept)
            {
                tools.Add(piece);
                volume += Integral.Volume(piece);
                foreach (Face face in piece.AllFaces())
                {
                    var surface = new FaceSurfaceAdaptor(face);
                    bool against = surface.GetType() switch
                    {
                        SurfaceKind.Plane => Math.Abs(surface.Plane().CoordinateSystem.ZDirection.Dot(rim.Axis.Direction)) >= 1 - 1e-9 && surface.Plane().DistanceTo(rim.Origin) <= Tolerance,
                        SurfaceKind.Cylinder => !cut.IsNewFace(face) && new Line3D(surface.Cylinder().Axis).DistanceTo(rim.Origin) <= Tolerance
                                                && Math.Abs(surface.Cylinder().Radius - rim.Radius) <= Tolerance,
                        SurfaceKind.Cone => !cut.IsNewFace(face),
                        _ => false,
                    };
                    double own = Integral.Area(face);
                    area += against ? -own : own;
                    around += own;
                }
            }
        }

        // Against the flat and the wall all over, and against nothing else: the volume and the area say so
        Shape? result = Boolean(new EngineFuse(), shape, tools, out History? made, simplify: true, keepSplits: true);
        // The slivers left where a boss just passes a wall are integrated to a few parts in ten thousand of what is added, the areas to one in a hundred thousand
        if (result is null || result.Value.AllSolids().Length != 1 || !ByItsOwnSize(shape, result.Value, volume, area, around, close: 1e-3, closeArea: 2e-5)
            || Checked(shape, result.Value.AllSolids()[0], made ?? new History(), volume, area,
                       [.. feet.SelectMany(static f => f.Arcs.Select(a => ((Shape)a, (Func<Face, bool>)(face => f.Cutter.IsNewFace(face)))))], true) is not { } proved)
        {
            return null;
        }
        Interlocked.Increment(ref s_feetBuilt);
        return proved;
    }

    private static bool OnCircle(Edge edge, in Circle3D circle)
    {
        var curve = new EdgeCurveAdaptor(edge);
        return curve.GetType() == CurveKind.Circle && curve.Circle().Origin.DistanceTo(circle.Origin) <= Tolerance && Math.Abs(curve.Circle().Radius - circle.Radius) <= Tolerance;
    }

    // Whether the middle of an edge lies on a shape
    private static bool OnShape(Shape shape, Edge edge)
    {
        var curve = new EdgeCurveAdaptor(edge);
        Point3D middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
        return MeasureOperations.Distance(shape, new MakeVertex(middle).Vertex()).TryGetValue(out var off) && off.Value <= 10 * Tolerance;
    }
}
