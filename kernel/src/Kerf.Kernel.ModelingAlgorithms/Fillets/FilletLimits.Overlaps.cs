// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// Two rounds that overlap, as the feet of two bosses closer together than their radii (lane FOF; decisions 87101 to 87104). Beside a boss
// whose foot is rounded already there are two right answers for the next foot, and both are given. The round of the bare edge joined to the
// foot there is, which leaves a crease between them; and the ball rolled on up that foot, which is tangent to the plate, leaving none.
internal static partial class FilletLimits
{
    // Points each way across a face looked for in the other round, nearer together towards the face's ends: two rounds that overlap a little do
    // so along their outermost edges. And the most that are asked of the solid
    private const int OverlapAcross = 48;
    private const int OverlapAlong = 12;
    private const int MostOverlapPoints = 256;

    /// <summary>
    /// Whether a union of a part and some features, or a cut of hollows from it, counts twice what the part's blend and a feature both
    /// take. Where two rounds tangent to one plane cross next to it, the Boolean can miss where they do and keep both whole, one inside the
    /// other: the result checks as valid, and its volume is the two inputs' together, which breaks no rule of volumes. It is found by a
    /// feature's points that are inside the other, and settled by what the two have in common (decision 87102).
    /// </summary>
    private static bool CountedTwice(Shape before, Shape made, IReadOnlyList<Feature> joined, Shape part)
    {
        double all = joined.Sum(static f => Math.Abs(f.Volume));
        double claimed = Math.Abs(Apart(made, before));
        if (Math.Abs(claimed - all) > 1e-6 * all)
        {
            return false;
        }

        // Only a face the blend made can be in a feature's way: the rest is as it was in the part
        var own = new HashSet<Surface?>(part.AllFaces().Select(static f => Tool.Surface(f, out _)), ReferenceEqualityComparer.Instance);
        BoundingBox[] fresh = [.. before.AllFaces().Where(f => !own.Contains(Tool.Surface(f, out _))).Select(static f => f.BoundsOrThrow(optimal: false))];
        Kerf.Engine.Classification.SolidClassifier? classifier = null;
        double shared = 0;
        foreach (Feature feature in joined)
        {
            Containment within = feature.Volume > 0 ? Containment.In : Containment.Out;
            Point3D[] points = [.. feature.Faces.SelectMany(f => Fine(ShapeCasts.Face(f), fresh))];
            int every = Math.Max(1, (points.Length + MostOverlapPoints - 1) / MostOverlapPoints);
            bool overlaps = false;
            for (int i = 0; i < points.Length && !overlaps; i += every)
            {
                Cancellation.ThrowIfRequested();
                classifier ??= new Kerf.Engine.Classification.SolidClassifier(before);
                classifier.Perform(points[i], 10 * Tolerance);
                overlaps = classifier.State() == within;
            }
            if (!overlaps)
            {
                continue;
            }
            Result<ShapeWithHistory<Shape>> common = feature.Volume > 0
                ? Kerf.Booleans.BooleanOperations.Intersect([before], [feature.Solid], AsItIs)
                : Kerf.Booleans.BooleanOperations.Cut([feature.Solid], [before], AsItIs);
            if (!common.TryGetValue(out ShapeWithHistory<Shape>? both) || both.Shape.AllSolids().Length == 0)
            {
                return true;
            }
            shared += both.Shape.AllSolids().Sum(static s => Math.Abs(Integral.Volume(s)));
        }
        return Math.Abs(claimed - (all - shared)) > Math.Max(1e-9 * all, 0.1 * shared);
    }

    /// <summary>Of whole circles that share a plane, on edges that all turn one way, the one of the largest radius: where their rounds overlap, no one tool makes them
    /// all, and it goes first, so that the ball of a smaller one that passes between can roll on up it. Null where they aren't all such
    /// (decision 87104).</summary>
    private static EdgeFillet? LargestRim(Neighbours neighbours, EdgeFillet[] rims)
    {
        if (rims.Length < 2 || rims.Select(r => ReadRim(neighbours, r.Edge)!.Value.IsConvex).Distinct().Count() != 1)
        {
            return null;
        }
        Shape[] faces = [.. rims.SelectMany(r => neighbours.Faces(r.Edge)).Select(static f => (Shape)f)];
        var once = new HashSet<Shape>(ShapeHasher.Instance);
        var twice = new HashSet<Shape>(faces.Where(f => !once.Add(f)), ShapeHasher.Instance);
        return twice.Count == 1 && neighbours.Normal(ShapeCasts.Face(twice.First())) is not null ? rims.MaxBy(static r => r.Radius) : null;
    }

    // Points across a face inside one of the boxes, close together at its ends
    private static IEnumerable<Point3D> Fine(Face given, BoundingBox[] boxes)
    {
        BoundingBox own = given.BoundsOrThrow(optimal: false);
        BoundingBox[] near = [.. boxes.Where(b => b.Intersects(own))];
        if (near.Length == 0)
        {
            yield break;
        }
        Face face = ShapeCasts.Face(given.Oriented(Orientation.Forward));
        var surface = new FaceSurfaceAdaptor(face);
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        // The longer way gets more of them
        surface.D1((u1 + u2) / 2, (v1 + v2) / 2, out _, out Vector3D du, out Vector3D dv);
        bool longU = du.Magnitude * (u2 - u1) >= dv.Magnitude * (v2 - v1);
        int across = longU ? OverlapAcross : OverlapAlong, along = longU ? OverlapAlong : OverlapAcross;
        var inside = new FClass2d(face, 1e-9);
        for (int i = 0; i < across; i++)
        {
            for (int j = 0; j < along; j++)
            {
                var uv = new Point2D(Place(u1, u2, i, across, longU), Place(v1, v2, j, along, !longU));
                Point3D at = surface.Value(uv.X, uv.Y);
                if (near.Any(b => b.Contains(at)) && inside.Perform(uv) == Containment.In)
                {
                    yield return at;
                }
            }
        }

        // Evenly along the face, and by the cosine across it
        static double Place(double from, double to, int i, int count, bool even) =>
            from + (to - from) * (even ? (i + 0.5) / count : (1 - Math.Cos(Math.PI * (i + 0.5) / count)) / 2);
    }

    /// <summary>
    /// Whether every point looked at of the faces a fillet made is on a ball of its radius, on the edge's own side, that touches the part and goes
    /// into it nowhere: the ball rolled between whatever faces it met, another round's foot among them, or came to rest on an edge of one. For a
    /// result that has no other to be held to (decision 87103).
    /// </summary>
    private static bool BallClears(Shape shape, Shape made, int way, Asked blend)
    {
        if (way == 0 || blend.Size is not { } radius || blend.ReachesOf is not RoundKind kind)
        {
            return false;
        }
        double allowed = Math.Max(Math.Max(kind.Options.Tolerances.Approximation3D, 2 * Target(radius)), FitOff * radius);
        var before = new HashSet<Surface?>(shape.AllFaces().Select(static f => Tool.Surface(f, out _)), ReferenceEqualityComparer.Instance);
        var there = new Made(shape);
        bool any = false;
        foreach (Face face in made.AllFaces().Where(f => !before.Contains(Tool.Surface(f, out _))))
        {
            var surface = new FaceSurfaceAdaptor(face);
            foreach (Point2D uv in Across(face, 3))
            {
                Cancellation.ThrowIfRequested();
                surface.D1(uv.X, uv.Y, out Point3D at, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                if (normal.Magnitude <= 1e-12)
                {
                    continue;
                }
                Point3D center = at + Outward(face, normal * (1 / normal.Magnitude)) * (way * radius);
                if (there.State(new Spot(face, center, Tolerance)) != (way > 0 ? Containment.Out : Containment.In)
                    || Math.Abs(shape.AllShells().Min(s => Distance(center, s)) - radius) > allowed)
                {
                    return false;
                }
                any = true;
            }
        }
        return any;
    }
}
