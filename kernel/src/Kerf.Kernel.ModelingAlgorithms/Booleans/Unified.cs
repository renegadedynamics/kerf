// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a unification (OCCT's <c>ShapeUpgrade_UnifySameDomain</c>, a Boolean's <c>SimplifyResult</c> or <c>Unify</c>) left
/// the shape it was given as it was: only tidying, it may merge faces lying on one surface, never move a boundary (decision
/// 5904). Asked only where it changed a face on a sphere made with the spheres turned (decision 5901); then the faces it
/// changed are compared by the divergence theorem and, where they differ, the whole volumes (or, holding no solid, the areas
/// of the faces it changed), to the tolerance over the area of the faces it changed and the precision they are measured to. A
/// sphere's cap fused with its copy 1e-3 along y, made with the spheres turned, was right; unified, two slivers of its plane
/// were merged into the plane's face and the sphere's face lost 0.059 of its area, the volume 1.46 short, which no check of
/// the whole could see (2.2e-6 of it).
/// </summary>
internal static class Unified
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
    internal static bool Kept(Shape given, Shape unified, Func<double> tolerance)
    {
        if (given.IsNull || unified.IsNull || given.IsSame(unified) || (!AnyAsked(unified) && !AnyAsked(given)))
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
        if (!gone.Concat(made).Any(Asked))
        {
            return true;
        }

        try
        {
            Shape before = Compound(gone), after = Compound(made);
            double area = FacesArea(before);
            if (!given.AllSolids().Any())
            {
                double areaAfter = FacesArea(after);
                return Math.Abs(areaAfter - area) <= Rounding * Math.Max(area, areaAfter) + tolerance() * Math.Sqrt(area);
            }

            // First the faces changed alone, by the divergence theorem, which a face kept adds to both sides alike: where those
            // agree, the boundary didn't move. Unify merges faces in every Kerf.Modeling Boolean, and the whole volumes cost a
            // plate of 80 features half as much again as its unification (review 2 of the lane)
            double changedBefore = Flux(before), changedAfter = Flux(after);
            if (Math.Abs(changedAfter - changedBefore) <= tolerance() * area + Rounding * Math.Max(Math.Abs(changedBefore), Math.Abs(changedAfter)))
            {
                return true;
            }

            // Then the whole volumes, which decide: the faces changed alone don't always tell, as what bounds them where they
            // meet the faces left alone (the gaps closed inside a vertex's tolerance, decision 2257) isn't theirs. A thread's cut,
            // unified to the same volume to 2e-12, had the faces it changed 3.3 apart
            double volumeBefore = given.IntegrateVolume(Precise), volumeAfter = unified.IntegrateVolume(Precise);
            return Math.Abs(volumeAfter - volumeBefore) <= tolerance() * area + Rounding * Math.Max(Math.Abs(volumeBefore), Math.Abs(volumeAfter));
        }
        catch (Exception e) when (e is UnconfirmedMeasureException || Refusal.IsFailure(e))
        {
            return false;
        }
    }

    // The volume faces bound by the divergence theorem, from the origin, each as it is used: for faces that don't close, a share
    // that only a difference of two sets with one boundary makes a volume of
    private static double Flux(Shape faces)
    {
        var properties = new Properties();
        MassPropertiesBuilder.VolumeProperties(faces, properties, Precise.Tolerance, massOnly: true);
        return properties.Mass();
    }

    // Whether a face's merging is measured: one on a sphere made with the spheres turned (decision 5901), whose curves on it
    // are fitted. The boundaries moved by merging were on such spheres (a cap's, and a lens's in the next Boolean); merging faces
    // elsewhere is what unification does every day, and Unify runs on every Kerf.Modeling Boolean: measuring an ordinary
    // plate's merged faces cost its unification a third as much again, and two overlapping filleted boxes' four times (review 2
    // of the lane)
    private static bool Asked(Shape shape) => TurnedSpheres.IsTurned(Tool.Surface(ShapeCasts.Face(shape)));

    // Whether a shape has a face whose merging is measured, looked at before the faces are matched
    private static bool AnyAsked(Shape shape)
    {
        for (var faces = new Explorer(shape, ShapeType.Face); faces.More(); faces.Next())
        {
            if (Asked(faces.Current()))
            {
                return true;
            }
        }
        return false;
    }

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
        for (var explorer = new Explorer(shape, ShapeType.Face); explorer.More(); explorer.Next())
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
