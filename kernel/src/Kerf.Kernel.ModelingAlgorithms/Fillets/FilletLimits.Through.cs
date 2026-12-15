// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Fillets;

// Rounds that run into something else of the part (lane FF; decisions 90601 to 90606, placeholders). On a straight convex edge
// between planes whose ends are square, the round is the edge's two faces' own: the material between them, the edge and the
// cylinder, cut away along the edge. ChFi3d makes that cylinder, but where it runs into the rest of the part it can go wrong
// without a word: through a thin wall into the space behind it, its face crossing the faces there (a shelled box rounded
// wider than its wall), or resting its ball on the edge of a hole in a face beside the edge, which keeps the hole's rim and
// leaves material the round would cut (a B-spline patch, not the cylinder). Here the round is cut as that region instead, the
// same answer whether the hole or the wall's far side came before the round or after it.
internal static partial class FilletLimits
{
    /// <summary>
    /// The fillet cut as its round's region, for a convex straight edge between planes, the edges apart and their ends
    /// square, where ChFi3d's own result can't be used; null if the edges aren't all such, or the cut doesn't check out.
    /// </summary>
    public static EngineOutcome? RoundCut(Shape shape, EdgeFillet[] specs, FilletOptions options)
    {
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.EndRadius is not null))
        {
            return null;
        }
        return Safely(() => StraightCuts(shape, specs) is { } cuts ? CutThrough(shape, cuts) : null);
    }

    /// <summary>The chamfer cut as its section's region, under the same conditions as <see cref="RoundCut"/>; by distances only.</summary>
    public static EngineOutcome? ChamferCut(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options)
    {
        if (options.Mode != ChamferMode.ByDistances || specs.Any(static s => s.Angle?.Radians is not null))
        {
            return null;
        }
        return Safely(() => StraightCuts(shape, specs.Select(static s => (s.Edge, (s.Distance, s.SecondDistance ?? s.Distance), (double?)null)), referenceFaces) is { } cuts
            ? CutThrough(shape, cuts) : null);
    }

    /// <summary>
    /// Whether a face ChFi3d made for these edges isn't on its round: every face it builds on a straight edge between planes is
    /// the cylinder, unless its ball has come to rest on something it ran into (decision 90603, placeholder). False where the
    /// edges aren't all convex straight edges between planes with square ends, apart, of one constant radius each.
    /// </summary>
    public static bool OffRound(Shape shape, EdgeFillet[] specs, FilletOptions options, IEnumerable<Shape> filletFaces)
    {
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.EndRadius is not null))
        {
            return false;
        }
        // Every face a cylinder, as ChFi3d makes the round between planes: nothing to ask, at the cost of a surface type a face
        Shape[] faces = [.. filletFaces.Where(static f => f.Type == ShapeKind.Face)];
        if (faces.All(static f => new FaceSurfaceAdaptor(ShapeCasts.Face(f)).GetType() == SurfaceKind.Cylinder))
        {
            return false;
        }
        Cutter[]? cuts;
        try
        {
            cuts = StraightCuts(shape, specs);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return false;
        }
        if (cuts is null)
        {
            return false;
        }
        foreach (Shape made in faces)
        {
            Face face = ShapeCasts.Face(made);
            if (!cuts.Any(c => c.IsNewFace(face)))
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>The failure where ChFi3d's fillet is off its round and the round's cut didn't check out.</summary>
    public static Diagnostic OffRoundFailure(EdgeFillet[] specs, string what = "fillet", string size = "radius") =>
        Diagnostic.Error(FilletDiagnostics.OffRound,
            $"The {what} with a {size} of {specs.Max(static s => s.Radius):G6} on {Edges([.. specs.Select(static s => s.Edge)])} runs into something beside the edge, "
            + "where the algorithm rested its ball on an edge instead of rounding the edge, and the round couldn't be cut there in its place.")
            .WithShapes(specs.Select(static s => (Shape)s.Edge));

    /// <summary>The warning on a fillet or chamfer cut through a wall beside its edge.</summary>
    public static Diagnostic ThroughWallWarning(Edge[] edges, double value, string what, string size) =>
        Diagnostic.Warning(FilletDiagnostics.ThroughWall,
            $"The {what} with a {size} of {value:G6} on {Edges(edges)} is wider than a wall beside the edge and cuts through it, opening the part "
            + $"into the space behind: it's the edge's {(what == "fillet" ? "round" : "chamfer")}, cut as if that space came after it. A smaller {size} keeps the wall closed.")
            .WithShapes(edges.Select(static e => (Shape)e));

    // The cuts of straight convex edges between planes, apart, each end a corner of three faces square to the edge; null if any isn't
    private static Cutter[]? StraightCuts(Shape shape, EdgeFillet[] specs) =>
        StraightCuts(shape, specs.Select(static s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius)), null);

    private static Cutter[]? StraightCuts(Shape shape, IEnumerable<(Edge Edge, (double A, double B) Sizes, double? Radius)> items, Face[]? referenceFaces)
    {
        var parts = items.ToArray();
        if (parts.Length == 0 || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }

        // Cheap tests first, as every fillet that ChFi3d builds asks: straight edges, apart (no vertex twice)
        var ends = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (var part in parts)
        {
            if (Tool.Degenerated(part.Edge) || new EdgeCurveAdaptor(part.Edge).GetType() != CurveKind.Line)
            {
                return null;
            }
            foreach (Vertex vertex in part.Edge.AllVertices())
            {
                if (!ends.Add(vertex))
                {
                    return null;
                }
            }
        }
        var neighbours = new Neighbours(shape);
        var cuts = new Cutter[parts.Length];
        for (int i = 0; i < parts.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (Read(neighbours, parts[i].Edge) is not { IsConvex: true } corner || !EndsSquare(neighbours, corner))
            {
                return null;
            }
            double on1, on2;
            if (parts[i].Radius is { } r)
            {
                on1 = on2 = r * corner.ContactPerRadius;
            }
            else
            {
                bool referenceIsOne = referenceFaces is null || corner.One.Face.IsSame(referenceFaces[i]);
                on1 = referenceIsOne ? parts[i].Sizes.A : parts[i].Sizes.B;
                on2 = referenceIsOne ? parts[i].Sizes.B : parts[i].Sizes.A;
            }
            cuts[i] = new Cutter(corner, on1, on2, parts[i].Radius);
            if (!ContactsWithin(cuts[i]))
            {
                return null;
            }
        }
        return cuts;
    }

    // Whether each contact line lies within its face's outer boundary, a hole in it or not, at nine points along the edge: where it
    // runs past the face's far edge onto the next face (one ChFi3d calls tangent, decision 1899), the ball touches that face and
    // ChFi3d's surface is right though it isn't the cylinder, and cutting the corner as if the face went on would be wrong
    private static bool ContactsWithin(in Cutter cut)
    {
        foreach ((Face face, bool first) in new[] { (cut.Corner.One.Face, true), (cut.Corner.Two.Face, false) })
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Plane)
            {
                return false;
            }
            var outline = new Kerf.Engine.Construction.Api.MakeFace(surface.Plane());
            outline.Add(BrepTools.OuterWire(face));
            if (!outline.IsDone)
            {
                return false;
            }
            Face outer = outline.Face();
            double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
            for (int i = 1; i <= 9; i++)
            {
                Point3D along = cut.Corner.Start.Translated(new Vector3D(cut.Corner.Along) * (cut.Corner.Length * i / 10));
                Point3D contact = first ? cut.Contact1(along) : cut.Contact2(along);
                var classifier = new Kerf.Engine.Classification.FaceClassifier(outer, contact, tolerance);
                if (classifier.State() is not (Containment.In or Containment.On))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // The shape less each cut's region, checked (decision 90604, placeholder): what's taken away is the shape within the tools,
    // found by a second Boolean, and it has to lie inside the corner each tool rounds (between its two faces' planes and its
    // edge's ends: a tool stands out past them, and must cut nothing there); the result's volume and what's taken away make up
    // the shape's; and the result is valid
    private static EngineOutcome? CutThrough(Shape shape, Cutter[] cuts)
    {
        Shape[] tools = [.. cuts.Select(static c => c.Tool())];
        Shape? result = Boolean(new EngineCut(), shape, tools, out History? made);
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return null;
        }
        Shape? taken = Boolean(new EngineCommon(), shape, tools, out _);
        if (taken is null)
        {
            return null;
        }
        double takenVolume = taken.Value.AllSolids().Length == 0 ? 0 : Integral.Volume(taken.Value);
        if (!InsideCorners(taken.Value, cuts))
        {
            return null;
        }
        Shape solid = result.Value.AllSolids()[0];
        return Checked(shape, solid, made ?? new History(), -takenVolume, null,
                       [.. cuts.Select(static c => ((Shape)c.Corner.Edge, (Func<Face, bool>)(f => c.IsNewFace(f))))], ownSize: true);
    }

    // Every point of what's taken away, at its vertices and on a grid over each face, within one of the corners: on the inner side
    // of both its faces' planes and between its edge's ends, to the shape's tolerance
    private static bool InsideCorners(Shape taken, Cutter[] cuts)
    {
        double tolerance = Math.Max(Tolerance, 10 * Precision.Confusion());
        foreach (Vertex vertex in taken.AllVertices())
        {
            if (!Inside(Tool.Pnt(vertex), Math.Max(tolerance, 2 * Tool.Tolerance(vertex))))
            {
                return false;
            }
        }
        foreach (Face face in taken.AllFaces())
        {
            Cancellation.ThrowIfRequested();
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            var surface = new FaceSurfaceAdaptor(face);
            double faceTolerance = Math.Max(tolerance, 2 * Tool.Tolerance(face));
            for (int i = 0; i <= 4; i++)
            {
                for (int j = 0; j <= 4; j++)
                {
                    Point2D uv = new(u1 + (u2 - u1) * i / 4, v1 + (v2 - v1) * j / 4);
                    if (!PointInFace(face, uv))
                    {
                        continue;
                    }
                    if (!Inside(surface.Value(uv.X, uv.Y), faceTolerance))
                    {
                        return false;
                    }
                }
            }
        }
        return true;

        bool Inside(in Point3D p, double tol)
        {
            foreach (Cutter cut in cuts)
            {
                Corner c = cut.Corner;
                double along = new Vector3D(c.Start, p).Dot(new Vector3D(c.Along));
                if (along < -tol || along > c.Length + tol)
                {
                    continue;
                }
                if (new Vector3D(c.Start, p).Dot(new Vector3D(c.One.Normal)) > tol || new Vector3D(c.Start, p).Dot(new Vector3D(c.Two.Normal)) > tol)
                {
                    continue;
                }
                return true;
            }
            return false;
        }
    }

    // Whether a point of the face's parameters is inside its boundary
    private static bool PointInFace(Face face, in Point2D uv)
    {
        var classifier = new Kerf.Engine.Classification.FaceClassifier(face, uv, Precision.PConfusion());
        return classifier.State() is Containment.In or Containment.On;
    }
}
