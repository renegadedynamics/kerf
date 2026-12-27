// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a unification (OCCT's <c>ShapeUpgrade_UnifySameDomain</c>, a Boolean's <c>SimplifyResult</c> or <c>Simplify</c>) left
/// the shape it was given as it was: only tidying, it may merge faces lying on one surface, never move a boundary (decision
/// 2823). The faces it changed must cover the same area (decision 86904, <see cref="SameAreas"/>); where they don't, or where it
/// changed a face on a sphere made with the spheres turned (decision 2820), or near-coincident with
/// another of the shapes' spheres, the faces it
/// changed are compared by the divergence theorem and, where they differ, the whole volumes (or, holding no solid, the areas
/// of the faces it changed), to the tolerance over the area of the faces it changed and the precision they are measured to. A
/// sphere's cap fused with its copy 1e-3 along y, made with the spheres turned, was right; unified, two slivers of its plane
/// were merged into the plane's face and the sphere's face lost 0.059 of its area, the volume 1.46 short, which no check of
/// the whole could see (2.2e-6 of it).
/// </summary>
internal static partial class Unified
{
    // The precision each side's faces are integrated to, of its own figure
    private static readonly MassOptions Precise = new() { Tolerance = 1e-9 };

    // What rounding a figure may carry, of that figure, past the faces' tolerance over their area
    private const double Rounding = 1e-8;

    /// <summary>
    /// Whether <paramref name="unified"/>, the unification of <paramref name="given"/>, bounds the same volume (or, holding no
    /// solid, has the same area) to <paramref name="tolerance"/> over the area of the faces it changed; false where that couldn't
    /// be confirmed.
    /// </summary>
    internal static bool Kept(Shape given, Shape unified, Func<double> tolerance) => Kept(given, unified, tolerance, out _, out _);

    // The faces taken that are to blame where it wasn't, and the faces made
    private static bool Kept(Shape given, Shape unified, Func<double> tolerance, out List<Shape> blamed, out List<OnOneSurface> closed)
    {
        blamed = [];
        closed = [];
        if (given.IsDefault || unified.IsDefault || given.IsSame(unified))
        {
            return true;
        }
        var inGiven = Faces(given);
        var inUnified = Faces(unified);
        // A face kept is one the unified shape uses as the given one did; one used the other way round counts as changed
        static bool Alike(List<Shape> one, List<Shape> other) =>
            one.Select(static f => f.Orientation).Order().SequenceEqual(other.Select(static f => f.Orientation).Order());
        List<Shape> gone = [.. inGiven.Where(f => !inUnified.TryGetValue(f.Key, out List<Shape>? uses) || !Alike(f.Value, uses)).SelectMany(static f => f.Value)];
        List<Shape> made = [.. inUnified.Where(f => !inGiven.TryGetValue(f.Key, out List<Shape>? uses) || !Alike(f.Value, uses)).SelectMany(static f => f.Value)];
        if (gone.Count == 0 && made.Count == 0)
        {
            return true;
        }

        List<(Point3D Centre, double Radius)> asked = AskedSpheres(given, unified);
        bool Asked(Shape face) => Tool.Surface(ShapeCasts.Face(face)) is SphericalSurface sphere
            && asked.Exists(s => s.Centre.DistanceTo(sphere.Origin) <= Same * s.Radius && Math.Abs(s.Radius - sphere.Radius) <= Same * s.Radius);
        blamed = gone;

        try
        {
            Cover areas = SameAreas(gone, made, tolerance(), out List<OnOneSurface> all, out List<OnOneSurface> suspects);
            closed = all;
            bool isAsked = asked.Count > 0 && gone.Concat(made).Any(Asked);
            if (areas == Cover.Same && !isAsked)
            {
                return true;
            }
            blamed = [.. suspects.SelectMany(static s => s.Gone)];
            if (isAsked)
            {
                blamed.AddRange(gone.Where(Asked));
            }
            Shape before = Compound(gone), after = Compound(made);
            double area = FacesArea(before);
            bool SameArea(double one, double other) => Math.Abs(other - one) <= Rounding * Math.Max(one, other) + tolerance() * Math.Sqrt(one);
            if (!given.AllSolids().Any())
            {
                return SameArea(area, FacesArea(after)) && suspects.TrueForAll(s => SameArea(FacesArea(Compound(s.Gone)), FacesArea(Compound(s.Made))));
            }

            // First the faces changed alone, by the divergence theorem, which a face kept adds to both sides alike: where those
            // agree, the boundary didn't move. Unify merges faces in every Kerf.Modeling Boolean, and the whole volumes cost a
            // plate of 80 features half as much again as its unification (review 2 of the lane). Not where a surface's area
            // differs: a face lost or gained on a plane through the origin adds nothing here
            double changedBefore = Flux(before), changedAfter = Flux(after);
            if (areas != Cover.Other && (areas == Cover.Same || SameArea(area, FacesArea(after)))
                && Math.Abs(changedAfter - changedBefore) <= tolerance() * area + Rounding * Math.Max(Math.Abs(changedBefore), Math.Abs(changedAfter)))
            {
                return true;
            }

            // Then the whole volumes, which decide: the faces changed alone don't always tell, as what bounds them where they
            // meet the faces left alone (the gaps closed inside a vertex's tolerance, decision 2257) isn't theirs. A thread's cut,
            // unified to the same volume to 2e-12, had the faces it changed 3.3 apart
            double volumeBefore = given.IntegrateVolumeOrThrow(Precise), volumeAfter = unified.IntegrateVolumeOrThrow(Precise);
            return Math.Abs(volumeAfter - volumeBefore) <= tolerance() * area + Rounding * Math.Max(Math.Abs(volumeBefore), Math.Abs(volumeAfter));
        }
        catch (Exception e) when (e is UnconfirmedMeasureException || Refusal.IsFailure(e))
        {
            return false;
        }
    }

    /// <summary>
    /// The unification of <paramref name="given"/> by the unifier that <paramref name="make"/> sets up, and whether it kept the
    /// shape as it was (<see cref="Kept(Shape, Shape, Func{double})"/>) and valid. Where the faces of some surfaces, merged, moved the
    /// boundary or made an invalid face, those are left as they were and the rest is merged (decision 86907), which
    /// <c>IsPartial</c> says. A shape that isn't valid itself is unified once: its unification may be the better one.
    /// </summary>
    internal static (UnifySameDomain Unifier, bool IsKept, bool IsPartial) Unify(Shape given, Func<UnifySameDomain> make, Func<double> tolerance)
    {
        UnifySameDomain first = make();
        first.Build();
        bool isKept = Kept(given, first.InternalShape(), tolerance, out List<Shape> blamed, out List<OnOneSurface> surfaces);
        if (isKept)
        {
            blamed = Spoilt(surfaces);
        }
        if (blamed.Count == 0 || Validity.Problem(given, "The shape") is not null)
        {
            return (first, isKept, false);
        }
        var left = new List<Shape>();
        for (int round = 0; round < 3 && blamed.Count > 0; round++)
        {
            left.AddRange(blamed);
            UnifySameDomain next = make();
            foreach (Shape face in left)
            {
                foreach (ShapeKind kind in (ReadOnlySpan<ShapeKind>)[ShapeKind.Edge, ShapeKind.Vertex])
                {
                    for (var parts = new Explorer(face, kind); parts.More(); parts.Next())
                    {
                        next.KeepShape(parts.Current());
                    }
                }
            }
            try
            {
                next.Build();
            }
            catch (Exception e) when (Refusal.IsFailure(e))
            {
                break;
            }
            bool isRight = Kept(given, next.InternalShape(), tolerance, out blamed, out surfaces);
            if (isRight)
            {
                blamed = Spoilt(surfaces);
                if (blamed.Count == 0)
                {
                    return (next, true, true);
                }
            }
        }
        return (first, false, false);
    }

    // The faces taken of a surface where a face made isn't valid. Asked only of the faces whose loops a unification mends in ways
    // that can go wrong: those with a seam on a surface closed both ways, a point drawn out to an edge, edges inside, or an
    // edge left with no curve on it
    private static List<Shape> Spoilt(List<OnOneSurface> surfaces)
    {
        List<OnOneSurface> spoilt = surfaces.FindAll(static s => s.Made.Exists(static f => IsMended(f) && Validity.Problem(f, "The face") is not null));
        // A face made on a new surface, a copy, came from those of a surface that has none now
        return [.. surfaces.Where(s => spoilt.Contains(s) || s.Made.Count == 0 && spoilt.Exists(static t => t.Gone.Count == 0)).SelectMany(static s => s.Gone)];
    }

    private static bool IsMended(Shape shape)
    {
        Face face = ShapeCasts.Face(shape);
        bool isClosed = Tool.Surface(face) is { } surface && surface.IsUClosed && surface.IsVClosed;
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (edge.Orientation == Orientation.Internal || Tool.Degenerated(edge) || isClosed && Tool.IsClosed(edge, face)
                || Tool.CurveOnSurface(edge, face, out _, out _) is null)
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>Whether a solid of the shape whose shells are closed holds the point at infinity: a sign, which needs no volume.</summary>
    internal static bool IsInsideOut(Shape shape)
    {
        foreach (Solid solid in shape.AllSolids())
        {
            bool closed = false;
            for (var shells = new Iterator(solid); shells.More(); shells.Next())
            {
                closed = shells.Value().Type == ShapeKind.Shell && Tool.IsClosed(shells.Value());
                if (!closed)
                {
                    break;
                }
            }
            if (closed && SolidClassifier.InfinitePointState(solid, 1.0e-7) == Containment.In)
            {
                return true;
            }
        }
        return false;
    }

    // The volume faces bound by the divergence theorem, from the origin, each as it is used: for faces that don't close, a share
    // that only a difference of two sets with one boundary makes a volume of
    private static double Flux(Shape faces)
    {
        var properties = new Properties();
        MassPropertiesBuilder.VolumeProperties(faces, properties, Precise.Tolerance, massOnly: true);
        return properties.Mass();
    }

    // The spheres whose faces' merging is measured: one made with the spheres turned (decision 2820), whose curves on it are
    // fitted, and one near-coincident with another of the shapes' spheres, not the same: where faces on such spheres meet,
    // their crossing is near-tangent, and merging them moved the boundary (a cap's and a lens's, made turned; review 1 of the
    // lane). Their mark doesn't survive a copy, and a turned lens moved or read back from STEP, less a third sphere, was 0.62%
    // to 70% of the difference out (review 3), so the spheres are found by their geometry too, which survives. Merging faces
    // elsewhere is what unification does every day, on every Kerf.Modeling Boolean, and only its areas are asked first: measuring an ordinary
    // plate's merged faces cost its unification a third as much again, and two overlapping filleted boxes' four times (review 2)
    private static List<(Point3D Centre, double Radius)> AskedSpheres(Shape given, Shape unified)
    {
        var spheres = new List<(Point3D Centre, double Radius, bool Turned)>();
        foreach (Shape shape in new[] { given, unified })
        {
            for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
            {
                if (Tool.Surface(ShapeCasts.Face(faces.Current())) is SphericalSurface sphere
                    && !spheres.Exists(s => s.Centre.DistanceTo(sphere.Origin) <= Same * s.Radius && Math.Abs(s.Radius - sphere.Radius) <= Same * s.Radius))
                {
                    spheres.Add((sphere.Origin, sphere.Radius, TurnedSpheres.IsTurned(sphere)));
                }
            }
        }
        var asked = new List<(Point3D Centre, double Radius)>();
        for (int i = 0; i < spheres.Count; i++)
        {
            (Point3D centre, double radius, bool turned) = spheres[i];
            bool near = turned;
            for (int j = 0; j < spheres.Count && !near; j++)
            {
                near = j != i && spheres[j].Centre.DistanceTo(centre) + Math.Abs(spheres[j].Radius - radius) <= Near * radius;
            }
            if (near)
            {
                asked.Add((centre, radius));
            }
        }
        return asked;
    }

    // Spheres one: their centres and radii within this of the radius, as the same surface is
    private const double Same = 1e-9;

    // Spheres near-coincident: their centres' distance and radii's difference within this of the radius (the lane's spheres are
    // 1e-3 to 1e-7 of their radius apart; a part's spheres, fillets' corners and balls, are far more or exactly the same)
    private const double Near = 1e-2;

    // The area of faces, each as it is used
    private static double FacesArea(Shape faces)
    {
        var properties = new Properties();
        MassPropertiesBuilder.SurfaceProperties(faces, properties, Precise.Tolerance, massOnly: true);
        return properties.Mass();
    }

    // Each face's uses, by the face whatever its orientation
    private static Dictionary<Shape, List<Shape>> Faces(Shape shape)
    {
        var faces = new Dictionary<Shape, List<Shape>>(ShapeHasher.Instance);
        for (var explorer = new Explorer(shape, ShapeKind.Face); explorer.More(); explorer.Next())
        {
            Shape key = explorer.Current().Oriented(Orientation.Forward);
            if (!faces.TryGetValue(key, out List<Shape>? uses))
            {
                faces[key] = uses = [];
            }
            uses.Add(explorer.Current());
        }
        return faces;
    }

    private static Shape Compound(List<Shape> faces)
    {
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (Shape face in faces)
        {
            builder.Add(compound, face);
        }
        return compound;
    }
}
