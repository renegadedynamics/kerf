// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Takes the lid off an opening the engine left shut (decision 75001). A thick solid's rim is the opening's face rebuilt
/// from two boundaries: the opening's own and the one the offset's faces trace on its surface. Where the second lies inside
/// the first they make one face with a hole, the rim. Where an edge of the opening is concave, the offset beyond it runs past
/// the opening's edge, the two boundaries cross, and OCCT's loops (which never cut the opening's own edges) give two whole
/// faces instead, back to back: each closes its side, the solid passes every check of its form, and the opening is shut by a
/// lid of no thickness.
/// </summary>
/// <remarks>
/// The rim is what only one of the two faces covers, whichever way each part faces, and what both cover is the lid. So the
/// two, with the faces that meet them, are split by each other (a general fuse) and the parts they share are left out. The
/// result holds what the solid held, as a lid holds nothing; one that doesn't, or that isn't one closed solid, isn't taken,
/// and the offset is refused.
/// </remarks>
internal static class OffsetLids
{
    /// <summary>
    /// <paramref name="made"/> as it is where no opening has a lid; with its lids taken off; or a failure where they can't be.
    /// </summary>
    internal static EngineOutcome Open(EngineOutcome made, IReadOnlyList<Face> openings, string what)
    {
        if (!made.IsDone || made.History is not { } history || openings.Count == 0)
        {
            return made;
        }
        Shape solid = made.Shape();
        var faces = new List<Face>();
        for (var exp = new Explorer(solid, ShapeKind.Face); exp.More(); exp.Next())
        {
            faces.Add((Face)exp.Current());
        }
        // The rebuilt opening's faces that look out of the solid and those that look into it: a lid needs both
        var outer = new HashSet<Shape>(ShapeComparer.Same);
        var inner = new HashSet<Shape>(ShapeComparer.Same);
        var turning = new History();
        var inverted = new History();
        bool straightened = false;
        foreach (Face opening in openings)
        {
            Face[] on = [.. faces.Where(f => LiesOn(f, opening))];
            if (on.Length < 2)
            {
                continue;
            }
            // The faces about them put right first, on a copy of the list, as only a lid is a reason to change the solid
            if (!straightened)
            {
                straightened = true;
                for (int i = 0; i < faces.Count; i++)
                {
                    if (Chained(faces[i]) is { } right)
                    {
                        turning.AddModified(faces[i], right);
                        faces[i] = right;
                    }
                }
                on = [.. faces.Where(f => LiesOn(f, opening))];
            }
            for (int i = 0; i < on.Length; i++)
            {
                if (new FClass2d(on[i], Tolerances.Linear).PerformInfinitePoint() == Containment.In)
                {
                    Face over = TurnedOver(on[i]);
                    inverted.AddModified(on[i], over);
                    faces[faces.IndexOf(on[i])] = over;
                    on[i] = over;
                }
            }
            ILookup<bool, Face> turned = on.ToLookup(f => LooksBack(f, opening));
            Face[] outwards = [.. turned[false].Where(o => turned[true].Any(i => Overlap(o, i)))], inwards = [.. turned[true].Where(i => turned[false].Any(o => Overlap(o, i)))];
            outer.UnionWith(outwards.Select(static f => (Shape)f));
            inner.UnionWith(inwards.Select(static f => (Shape)f));
        }
        if (outer.Count == 0)
        {
            return made;
        }

        Shape[] first = Around(faces, outer, inner, null), second = Around(faces, inner, outer, first);
        Result<ShapeWithHistory<Shape>> splitting = BooleanOperations.Partition([Compound.Create(first), Compound.Create(second)], new BooleanOptions { CheckResult = false });
        if (!splitting.TryGetValue(out ShapeWithHistory<Shape>? split))
        {
            return Shut(what);
        }
        Shape[] Parts(Shape face) => split.History.Modified(face) is { Count: > 0 } parts ? [.. parts] : [face];
        var ofOuter = new HashSet<Shape>(outer.SelectMany(Parts), ShapeComparer.Same);
        var lid = new HashSet<Shape>(inner.SelectMany(Parts).Where(ofOuter.Contains), ShapeComparer.Same);
        if (lid.Count == 0)
        {
            return made;
        }

        var argument = new HashSet<Shape>([.. first, .. second], ShapeComparer.Same);
        var glue = new Quilt();
        foreach (Face face in faces)
        {
            if (!argument.Contains(face))
            {
                glue.Add(face);
                continue;
            }
            foreach (Shape part in Parts(face))
            {
                if (!lid.Contains(part))
                {
                    glue.Add(LooksBack((Face)part, face) ? part.Reversed() : part);
                }
            }
        }
        Solid opened = new();
        var builder = new BrepBuilder();
        builder.MakeSolid(ref opened);
        int shells = 0;
        for (var exp = new Explorer(glue.InternalShells(), ShapeKind.Shell); exp.More(); exp.Next())
        {
            Shape shell = exp.Current();
            if (!Tool.IsClosed(shell))
            {
                return Shut(what);
            }
            shell.Closed(true);
            builder.Add(opened, shell);
            shells++;
        }
        if (shells == 0)
        {
            return Shut(what);
        }
        opened.Closed(true);
        // The shells come out as their first faces run: the solid is the way round that holds something
        if (((Shape)opened).IntegrateVolumeOrThrow(Measured) < 0)
        {
            opened.Reverse();
        }
        ShapeHistory whole = ShapeHistory.Compose(ShapeHistory.FromEngine(history), ShapeHistory.FromEngine(turning), ShapeHistory.FromEngine(inverted), split.History);
        Shape result = opened;
        return made with { Shape = () => result, History = whole.ToEngine() };
    }

    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // The faces given and those that meet them at an edge or a corner, but for the others' and those taken already
    private static Shape[] Around(List<Face> faces, HashSet<Shape> core, HashSet<Shape> others, Shape[]? taken)
    {
        var corners = new HashSet<Shape>(core.SelectMany(static f => f.AllVertices()).Select(static v => (Shape)v), ShapeComparer.Same);
        var skip = new HashSet<Shape>(taken ?? [], ShapeComparer.Same);
        return [.. faces.Select(static f => (Shape)f).Where(f => core.Contains(f)
            || !others.Contains(f) && !skip.Contains(f) && f.AllVertices().Any(v => corners.Contains(v)))];
    }

    // The face with every edge running on from the one before it round its loop; null where they do, or can't be told to. OCCT runs
    // the offset's trace on an opening as if the opening's edge beside it were convex (BRepOffset_MakeOffset::Intersection3D:
    // "it is necessary to calculate Inside taking account of the concavity or convexity of edges between the cap and the
    // part", which it then doesn't), so beside a concave edge the trace runs against the rest of its loop, in the opening's face
    // and in the offset's alike. The way most of a loop's edges run is the loop's
    private static Face? Chained(Face face)
    {
        bool changed = false;
        Shape forward = ((Shape)face).Oriented(Orientation.Forward), made = forward.EmptyCopied();
        var builder = new BrepBuilder();
        for (var wires = new Iterator(forward); wires.More(); wires.Next())
        {
            var edges = new List<Edge>();
            for (var it = new Iterator(wires.Value()); it.More(); it.Next())
            {
                if (it.Value().Type == ShapeKind.Edge)
                {
                    edges.Add((Edge)it.Value());
                }
            }
            if (Against(edges) is not { } against)
            {
                builder.Add(made, wires.Value());
                continue;
            }
            changed = true;
            Wire loop = new();
            builder.MakeWire(ref loop);
            for (int i = 0; i < edges.Count; i++)
            {
                builder.Add(loop, against[i] ? ((Shape)edges[i]).Reversed() : edges[i]);
            }
            loop.Closed(true);
            builder.Add(made, loop);
        }
        return changed ? (Face)made.Oriented(face.Orientation) : null;
    }

    // Which edges of a loop run against the most of it; null where none does, or the edges don't make one plain loop
    private static bool[]? Against(List<Edge> edges)
    {
        var ends = new (Shape From, Shape To)[edges.Count];
        for (int i = 0; i < edges.Count; i++)
        {
            Exploration.Vertices(edges[i], out Vertex from, out Vertex to, true);
            if (from.IsDefault || to.IsDefault || from.IsSame(to))
            {
                return null;
            }
            ends[i] = (from, to);
        }
        var against = new bool[edges.Count];
        var seen = new bool[edges.Count];
        int at = 0, turned = 0;
        Shape head = ends.Length == 0 ? default : ends[0].To;
        for (int n = 1; n < edges.Count; n++)
        {
            seen[at] = true;
            int next = -1;
            for (int j = 0; j < edges.Count; j++)
            {
                if (!seen[j] && (ends[j].From.IsSame(head) || ends[j].To.IsSame(head)))
                {
                    if (next >= 0)
                    {
                        return null;
                    }
                    next = j;
                }
            }
            if (next < 0)
            {
                return null;
            }
            against[next] = !ends[next].From.IsSame(head);
            turned += against[next] ? 1 : 0;
            head = against[next] ? ends[next].From : ends[next].To;
            at = next;
        }
        if (turned == 0 || !ends[0].From.IsSame(head))
        {
            return null;
        }
        if (2 * turned > edges.Count)
        {
            for (int i = 0; i < against.Length; i++)
            {
                against[i] = !against[i];
            }
        }
        return against;
    }

    // The face with its loops and its side turned over, its edges running as they did in the solid
    private static Face TurnedOver(Face face)
    {
        Shape forward = ((Shape)face).Oriented(Orientation.Forward), over = forward.EmptyCopied();
        var builder = new BrepBuilder();
        for (var it = new Iterator(forward); it.More(); it.Next())
        {
            builder.Add(over, it.Value().Reversed());
        }
        return (Face)over.Oriented(face.Orientation == Orientation.Reversed ? Orientation.Forward : Orientation.Reversed);
    }

    // Whether a face lies on the opening's surface: the middles of its edges do, and the middle of its parameters, on a surface
    // of the same kind. The engine can give the offset's trace a loop turned the wrong way about for its face, so nothing here
    // asks what is inside the face (no point is, to a classifier or a hatcher)
    private static bool LiesOn(Face face, Face opening)
    {
        FaceSurfaceAdaptor own = new(face, false), other = new(opening, false);
        if (own.GetType() != other.GetType())
        {
            return false;
        }
        Surface surface = Tool.Surface(opening)!;
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(opening) + Tool.Tolerance(face));
        bool On(double u, double v, double more) =>
            own.Value(u, v) is var p && surface.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= tolerance + more;
        foreach (Edge edge in face.AllEdges())
        {
            if (!(Middle(edge, face) is { } at && On(at.X, at.Y, Tool.Tolerance(edge))))
            {
                return false;
            }
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        return On((u0 + u1) / 2, (v0 + v1) / 2, 0);
    }

    private static Point2D? Middle(Edge edge, Face face) =>
        Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve ? curve.Value((first + last) / 2) : null;

    // Whether a face on the opening's surface looks the other way from the opening, at the middle of one of its edges
    private static bool LooksBack(Face face, Face opening)
    {
        FaceSurfaceAdaptor own = new(face, false), other = new(opening, false);
        Surface surface = Tool.Surface(opening)!;
        double most = 0;
        foreach (Edge edge in face.AllEdges())
        {
            if (Middle(edge, face) is not { } at)
            {
                continue;
            }
            own.D1(at.X, at.Y, out Point3D p, out Vector3D du, out Vector3D dv);
            if (!surface.TryProjectNearest(p, out var on))
            {
                continue;
            }
            other.D1(on.U, on.V, out _, out Vector3D eu, out Vector3D ev);
            Vector3D n = du.Cross(dv), m = eu.Cross(ev);
            double cosine = n.Magnitude > 1e-12 && m.Magnitude > 1e-12 ? n.Dot(m) / (n.Magnitude * m.Magnitude) : 0;
            most = Math.Abs(cosine) > Math.Abs(most) ? cosine : most;
        }
        return most < 0 != (face.Orientation != opening.Orientation);
    }

    private static bool Overlap(Face a, Face b)
    {
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(a) + Tool.Tolerance(b));
        BoundingBox x = a.BoundsOrThrow(optimal: false).Enlarged(tolerance), y = b.BoundsOrThrow(optimal: false);
        return x.Minimum.X <= y.Maximum.X && y.Minimum.X <= x.Maximum.X && x.Minimum.Y <= y.Maximum.Y && y.Minimum.Y <= x.Maximum.Y
               && x.Minimum.Z <= y.Maximum.Z && y.Minimum.Z <= x.Maximum.Z;
    }

    private static EngineOutcome Shut(string what) =>
        new(false, static () => default, Failure: Diagnostic.Error(OffsetDiagnostics.Failed,
            $"{what} couldn't be built: the offset runs past an edge of an opening, where the opening came out shut by a face of no thickness, and it couldn't be opened."));
}
