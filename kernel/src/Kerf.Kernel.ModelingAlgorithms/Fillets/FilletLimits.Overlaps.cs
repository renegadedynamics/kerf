// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using BooleanVolumes = Kerf.Booleans.BooleanVolumes;

namespace Kerf.Fillets;

// Two rounds that overlap, as the feet of two bosses closer together than their radii (lane FOF; decisions 87101 to 87104): their union, whichever is
// made first and whether in one call or two, or a failure.
internal static partial class FilletLimits
{
    private const string Overlapping = "overlap, and couldn't be joined where they cross";

    // Measured: of 80 that couldn't be, 67 were joined with the later radius a tenth larger, and 75 were clear with it a tenth smaller
    private const string Joins = "Two that only just overlap are the hardest to join: with a radius a tenth or so larger they often are, and with one smaller they may be clear of one another.";

    /// <summary>
    /// Where a result keeps two overlapping rounds whole, or null. Rounds tangent to one face cross next to it at a small angle, and the Boolean
    /// can miss where they do: the result checks as valid, and what the two share is in its volume twice, which breaks no rule of volumes.
    /// Their contacts on the face still cross, at a large angle, and what is inside both comes out as a face of its own, on the same surface the other
    /// way up, that meets the rest at the crossings: exact at any size. A right result can have a face turned over too, as the end of a pin that the
    /// round of the bar it stands on lays bare; but there the material the round took was over it, and here nothing the round does could have made
    /// it: a round that fills clears nothing in front of a face, and one that cuts puts nothing behind it (decision 87102).
    /// </summary>
    private static Point3D? KeptTwice(Shape before, Shape made, IEnumerable<Edge> blended)
    {
        var had = new HashSet<Shape>(before.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        Dictionary<Shape, List<Face>>? at = null;
        Neighbours? neighbours = null;
        foreach (Face face in made.AllFaces())
        {
            if (had.Contains(face))
            {
                continue;
            }
            if (at is null)
            {
                at = new(ShapeHasher.Instance);
                foreach (Face each in made.AllFaces())
                {
                    foreach (Vertex vertex in each.AllVertices())
                    {
                        (at.TryGetValue(vertex, out List<Face>? own) ? own : at[vertex] = []).Add(each);
                    }
                }
            }
            foreach (Vertex vertex in face.AllVertices())
            {
                if (at[vertex].Any(f => !f.IsSame(face) && Turned(face, f, Tool.Pnt(vertex))) && Impossible(face))
                {
                    return Tool.Pnt(vertex);
                }
            }
        }
        return null;

        bool Impossible(Face turned)
        {
            var surface = new FaceSurfaceAdaptor(turned);
            if (InteriorOf(turned) is not { } inside || !Foot(surface, inside, out _, out _, out Vector3D normal))
            {
                return true;
            }
            neighbours ??= new Neighbours(before);
            int turn = blended.Select(e => (Turn: Turn(neighbours, e), Off: Distance(inside, e))).Where(static e => e.Turn != 0).DefaultIfEmpty().MinBy(static e => e.Off).Turn;
            if (turn == 0)
            {
                return false;
            }
            var classifier = new Kerf.Engine.Classification.SolidClassifier(before);
            classifier.Perform(inside + Outward(turned, normal) * (turn * 10 * Tolerance), Tolerance);
            return classifier.State() == (turn > 0 ? Containment.In : Containment.Out);
        }
    }

    // Whether two faces that meet at a point are on one surface, each the other way up
    private static bool Turned(Face one, Face other, in Point3D at)
    {
        if (ReferenceEquals(Tool.Surface(one, out Placement here), Tool.Surface(other, out Placement there)) && here.Equals(there))
        {
            return one.Orientation != other.Orientation;
        }
        var first = new FaceSurfaceAdaptor(one);
        var second = new FaceSurfaceAdaptor(other);
        return first.GetType() == second.GetType() && IsElementary(first)
            && Foot(first, at, out _, out _, out Vector3D up) && Foot(second, at, out _, out _, out Vector3D down) && Outward(one, up).Dot(Outward(other, down)) < -1 + 1e-9
            && InteriorOf(one) is { } inside && Foot(second, inside, out _, out Point3D foot, out _) && (foot - inside).Magnitude <= Tolerance;
    }

    private static Point3D? InteriorOf(Face face)
    {
        Point3D at = default;
        Point2D uv = default;
        return AlgoTools3D.PointInFace(face, ref at, ref uv, new IntersectionContext()) == 0 ? at : null;
    }

    // The same where one that stands beside the round, or the ones sunk, is neither solid nor hollow for what is in it, as a boss with a bore on into the
    // plate: the fillet of the part with that filled, and that cut again. It's inside the other's own walls, so nothing the round adds is in it, and
    // the volume says so. Null where nothing in them is such, or it can't be done (decision 87103)
    private static Result<ShapeWithHistory<Shape>>? Unbored(Shape shape, List<Feature> features, Neighbours neighbours, int way, double volume, Asked blend)
    {
        var walls = new HashSet<Shape>(features.Where(static f => f.Mixed).SelectMany(static f => f.Faces), ShapeHasher.Instance);
        List<Feature> bores = AllFeatures(shape, neighbours, blend, (support, _) => walls.Contains(support));
        if (bores.Count == 0 || bores.Any(f => f.Volume > 0 == way > 0) || blend.ReachesOf is not RoundKind kind)
        {
            return null;
        }
        (Shape filled, History history, Dictionary<Shape, Face> bare) = Without(shape, bores);
        double held = bores.Sum(static f => f.Volume);
        if (!(Math.Abs(BooleanVolumes.VolumeOf(filled) + held - volume) <= 1e-7 * Math.Max(volume, volume - held) + Near(bores)))
        {
            return null;
        }
        Asked same = blend with { ReachesOf = kind with { Shape = filled } };
        Result<ShapeWithHistory<Shape>> done = WithFeatures(filled, blend.OnPart(filled, f => bare.TryGetValue(f, out Face face) ? ShapeCasts.Face(face.Oriented(f.Orientation)) : f, volume - held), same, cut: false);
        if (!done.IsSuccess)
        {
            return done.Diagnostics.Any(static d => d.Message.Contains(Overlapping, StringComparison.Ordinal))
                ? Result<ShapeWithHistory<Shape>>.Failure(Reaches(shape, features, blend, overlaps: true)) : (Result<ShapeWithHistory<Shape>>?)null;
        }
        Shape[] solids = [.. bores.Select(static f => f.Solid)];
        Result<ShapeWithHistory<Shape>> bored = way > 0 ? Kerf.Booleans.BooleanOperations.Cut([done.Value.Shape], solids, AsItIs) : Kerf.Booleans.BooleanOperations.Fuse([done.Value.Shape], solids, AsItIs);
        if (!bored.TryGetValue(out ShapeWithHistory<Shape>? made) || made.Shape.AllSolids().Length != 1
            || !(Math.Abs(Apart(made.Shape, done.Value.Shape) - held) <= Near(bores)))
        {
            return null;
        }
        history.Merge(done.Value.History.ToEngine(), keepsMakers: true);
        history.Merge(made.History.ToEngine(), keepsMakers: true);
        Shape built = made.Shape.AllSolids()[0];
        Result<ShapeWithHistory<Shape>> finished = blend.Finish(new EngineOutcome(true, () => built, history,
            Warnings: [.. done.Diagnostics.Concat(bored.Diagnostics).Where(static d => !d.IsError)]));
        return finished.IsSuccess ? finished : (Result<ShapeWithHistory<Shape>>?)null;
    }

    // Whether two rounds are joined along an edge that is off either: one looser than any there was, by more than a small part of
    // a round's radius, is held to its faces' surfaces, as a corner the edge ends at can be loose where the edge is right
    private static bool Roughly(IEnumerable<Shape> joined, Shape made, double radius)
    {
        double had = joined.SelectMany(static s => s.AllEdges()).Max(static e => Tool.Tolerance(e));
        double off = Math.Max(5e-6, 1e-5 * radius);
        Neighbours? neighbours = null;
        foreach (Edge edge in made.AllEdges().Where(e => Tool.Tolerance(e) is var t && t > 2 * had && t > off && !Tool.Degenerated(e)))
        {
            Cancellation.ThrowIfRequested();
            neighbours ??= new Neighbours(made);
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            foreach (Face face in neighbours.Faces(edge))
            {
                var surface = new FaceSurfaceAdaptor(face);
                for (int i = 0; i < 16; i++)
                {
                    Point3D at = curve.Value(first + (last - first) * (i + 0.5) / 16);
                    if (!Foot(surface, at, out _, out Point3D foot, out _) || (foot - at).Magnitude > off)
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // The failure for a result that did, with nothing beside the edges to name
    private static Diagnostic Twice(Asked blend, in Point3D at) =>
        Diagnostic.Error(FilletDiagnostics.SelfIntersecting,
            $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} and a round beside it at {At(at)} {Overlapping}. {Joins}")
            .WithShapes([.. blend.Edges.Select(static e => (Shape)e)]);

    /// <summary>Of whole circles that share a plane, on edges that all turn one way, the one of the smallest radius: where their rounds overlap, no one
    /// tool makes them all, and it goes first, the others being joined to its round. Null where they aren't all such (decision 87104).</summary>
    private static EdgeFillet? SmallestRim(Neighbours neighbours, EdgeFillet[] rims)
    {
        if (rims.Length < 2 || rims.Select(r => ReadRim(neighbours, r.Edge)!.Value.IsConvex).Distinct().Count() != 1)
        {
            return null;
        }
        Shape[] faces = [.. rims.SelectMany(r => neighbours.Faces(r.Edge)).Select(static f => (Shape)f)];
        var once = new HashSet<Shape>(ShapeHasher.Instance);
        var twice = new HashSet<Shape>(faces.Where(f => !once.Add(f)), ShapeHasher.Instance);
        return twice.Count == 1 && neighbours.Normal(ShapeCasts.Face(twice.First())) is not null ? rims.MinBy(static r => r.Radius) : null;
    }

    // Edges that are two or more whole inner wires of one flat face, a wire's all of one radius, by wire, the smallest radius first; null where they aren't
    private static List<EdgeFillet[]>? Feet(Neighbours neighbours, EdgeFillet[] specs)
    {
        foreach (Face face in neighbours.Faces(specs[0].Edge).Where(f => neighbours.Normal(f) is not null))
        {
            var feet = new List<EdgeFillet[]>();
            foreach (Wire wire in InnerWires(face))
            {
                Edge[] edges = [.. wire.AllEdges()];
                EdgeFillet[] own = [.. specs.Where(s => edges.Any(e => e.IsSame(s.Edge)))];
                if (own.Length > 0 && (own.Length != edges.Length || own.Any(s => s.Radius != own[0].Radius)))
                {
                    return null;
                }
                if (own.Length > 0)
                {
                    feet.Add(own);
                }
            }
            if (feet.Count > 1 && feet.Sum(static f => f.Length) == specs.Length)
            {
                return [.. feet.OrderBy(static f => f[0].Radius)];
            }
        }
        return null;
    }
}
