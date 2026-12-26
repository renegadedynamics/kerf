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
    // Points each way across a face, to find what of it is beside the other round, and then across that; and the most the solids are asked of
    private const int CoarseAcross = 96;
    private const int FineAcross = 24;
    private const int MostOverlapPoints = 128;

    /// <summary>
    /// Whether a union of a part and some features, or a cut of hollows from it, keeps a face of one that is inside the other. Where two
    /// rounds tangent to one plane cross next to it, the Boolean can miss where they do and keep both whole: the result checks as valid, and
    /// what they share is in its volume twice, which breaks no rule of volumes. A point of either's faces strictly inside the other is on
    /// no boundary of the right result, so one that is on this one's shows it (decision 87102).
    /// </summary>
    private static bool KeptInside(Shape before, Shape made, IReadOnlyList<Feature> joined, Shape part)
    {
        // Only a face the blend made can be in a feature's way: the rest is as it was in the part
        var own = new HashSet<Surface?>(part.AllFaces().Select(static f => Tool.Surface(f, out _)), ReferenceEqualityComparer.Instance);
        Face[] fresh = [.. before.AllFaces().Where(f => !own.Contains(Tool.Surface(f, out _)))];
        BoundingBox[] boxes = [.. fresh.Select(static f => f.BoundsOrThrow(optimal: false))];
        var result = new Made(made);
        foreach (Feature feature in joined)
        {
            Face[] faces = [.. feature.Faces.Select(static f => ShapeCasts.Face(f))];
            if (Kept(faces, boxes, before, feature.Volume > 0 ? Containment.In : Containment.Out)
                || Kept(fresh, [.. faces.Select(static f => f.BoundsOrThrow(optimal: false))], feature.Solid, Containment.In))
            {
                return true;
            }
        }
        return false;

        bool Kept(Face[] looked, BoundingBox[] near, Shape other, Containment within)
        {
            Spot[] spots = [.. looked.SelectMany(f => Beside(f, near))];
            int every = Math.Max(1, (spots.Length + MostOverlapPoints - 1) / MostOverlapPoints);
            Kerf.Engine.Classification.SolidClassifier? classifier = null;
            for (int i = 0; i < spots.Length; i += every)
            {
                Cancellation.ThrowIfRequested();
                classifier ??= new Kerf.Engine.Classification.SolidClassifier(other);
                classifier.Perform(spots[i].At, spots[i].Tolerance);
                if (classifier.State() == within && result.State(spots[i]) == Containment.On)
                {
                    return true;
                }
            }
            return false;
        }
    }

    // Points of a face that are in one of the boxes, however little of the face is: its parameters are gone over, and then what is near a box
    private static IEnumerable<Spot> Beside(Face given, BoundingBox[] boxes)
    {
        BoundingBox own = given.BoundsOrThrow(optimal: false);
        if (!boxes.Any(b => b.Intersects(own)))
        {
            yield break;
        }
        Face face = ShapeCasts.Face(given.Oriented(Orientation.Forward));
        var surface = new FaceSurfaceAdaptor(face);
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        double du = (u2 - u1) / CoarseAcross, dv = (v2 - v1) / CoarseAcross;
        surface.D1((u1 + u2) / 2, (v1 + v2) / 2, out _, out Vector3D alongU, out Vector3D alongV);

        // A cell's size, so that none beside a box is passed over
        double cell = (alongU.Magnitude * du) + (alongV.Magnitude * dv);
        FClass2d? inside = null;
        foreach (BoundingBox box in boxes.Where(b => b.Intersects(own)))
        {
            BoundingBox around = box.Enlarged(cell);
            double a1 = double.MaxValue, a2 = double.MinValue, b1 = double.MaxValue, b2 = double.MinValue;
            for (int i = 0; i <= CoarseAcross; i++)
            {
                for (int j = 0; j <= CoarseAcross; j++)
                {
                    double u = u1 + (i * du), v = v1 + (j * dv);
                    if (around.Contains(surface.Value(u, v)))
                    {
                        (a1, a2, b1, b2) = (Math.Min(a1, u), Math.Max(a2, u), Math.Min(b1, v), Math.Max(b2, v));
                    }
                }
            }
            if (a1 > a2)
            {
                continue;
            }
            (a1, a2, b1, b2) = (Math.Max(u1, a1 - du), Math.Min(u2, a2 + du), Math.Max(v1, b1 - dv), Math.Min(v2, b2 + dv));
            for (int i = 0; i < FineAcross; i++)
            {
                for (int j = 0; j < FineAcross; j++)
                {
                    var uv = new Point2D(a1 + ((a2 - a1) * (i + 0.5) / FineAcross), b1 + ((b2 - b1) * (j + 0.5) / FineAcross));
                    Point3D at = surface.Value(uv.X, uv.Y);
                    if (box.Contains(at) && (inside ??= new FClass2d(face, 1e-9)).Perform(uv) == Containment.In)
                    {
                        yield return new Spot(given, at, 10 * Tolerance);
                    }
                }
            }
        }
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
