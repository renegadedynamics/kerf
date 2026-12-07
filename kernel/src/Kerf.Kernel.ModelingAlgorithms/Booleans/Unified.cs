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
/// 5904). Asked only where it changed a face; then the whole volumes (or, holding no solid, the areas of the faces it
/// changed) are compared, to the tolerance over the area of the faces it changed and the precision they are measured to. A
/// sphere's cap fused with its copy 1e-3 along y, made with the spheres turned
/// (decision 5901), was right; unified, two slivers of its plane were merged into the plane's face and the sphere's face lost
/// 0.059 of its area, the volume 1.46 short, which no check of the whole could see (2.2e-6 of it).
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
    internal static bool Kept(Shape given, Shape unified, double tolerance)
    {
        if (given.IsNull || unified.IsNull || given.IsSame(unified))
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

        try
        {
            Shape before = Compound(gone), after = Compound(made);
            double area = FacesArea(before);
            if (!given.AllSolids().Any())
            {
                double areaAfter = FacesArea(after);
                return Math.Abs(areaAfter - area) <= Rounding * Math.Max(area, areaAfter) + tolerance * Math.Sqrt(area);
            }

            // The whole volumes: the faces changed alone don't tell, as what bounds them where they meet the faces left alone
            // (the gaps closed inside a vertex's tolerance, decision 2257) isn't theirs. A thread's cut, unified to the same volume
            // to 2e-12, had the faces it changed 3.3 apart
            double volumeBefore = given.IntegrateVolume(Precise), volumeAfter = unified.IntegrateVolume(Precise);
            return Math.Abs(volumeAfter - volumeBefore) <= tolerance * area + Rounding * Math.Max(Math.Abs(volumeBefore), Math.Abs(volumeAfter));
        }
        catch (Exception e) when (e is UnconfirmedMeasureException || Refusal.IsFailure(e))
        {
            return false;
        }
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
