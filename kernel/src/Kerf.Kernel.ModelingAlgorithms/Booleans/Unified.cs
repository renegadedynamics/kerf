// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a unification (OCCT's <c>ShapeUpgrade_UnifySameDomain</c>, a Boolean's <c>SimplifyResult</c> or <c>Unify</c>) left
/// the shape it was given as it was: only tidying, it may merge faces lying on one surface, never move a boundary (decision
/// 5904). Measured over the faces it changed alone: those of the shape given that the unified one hasn't, against those the
/// unified one has that the shape given hadn't. A sphere's cap fused with its copy 1e-3 along y, made with the spheres turned
/// (decision 5901), was right; unified, two slivers of its plane were merged into the plane's face and the sphere's face lost
/// 0.059 of its area, the volume 1.46 short, which no check of the whole could see (2.2e-6 of it).
/// </summary>
internal static class Unified
{
    // The precision each side's faces are integrated to, of its own figure
    private static readonly MassOptions Precise = new() { Tolerance = 1e-10 };

    // What rounding a side's figure may carry, of that figure, past the faces' tolerance over their area
    private const double Rounding = 1e-9;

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
        List<Shape> gone = [.. inGiven.Where(f => !inUnified.ContainsKey(f.Key)).SelectMany(static f => f.Value)];
        List<Shape> made = [.. inUnified.Where(f => !inGiven.ContainsKey(f.Key)).SelectMany(static f => f.Value)];
        if (gone.Count == 0 && made.Count == 0)
        {
            return true;
        }

        try
        {
            Shape before = Compound(gone), after = Compound(made);
            double area = before.IntegrateArea(Precise);
            if (!given.AllSolids().Any())
            {
                double areaAfter = after.IntegrateArea(Precise);
                return Math.Abs(areaAfter - area) <= Rounding * Math.Max(area, areaAfter) + tolerance * Math.Sqrt(area);
            }

            // About the middle of the faces changed, which the figures of each side are taken from: far from the origin their
            // terms would be as large as their distance from it
            BoundingBox box = before.BoundingBox().Union(after.BoundingBox());
            Vector3D back = new(box.Min.X + box.Max.X, box.Min.Y + box.Max.Y, box.Min.Z + box.Max.Z);
            var centred = new Placement(new Transform3D().WithTranslation(back * -0.5));
            double volumeBefore = before.Moved(centred).IntegrateVolume(Precise), volumeAfter = after.Moved(centred).IntegrateVolume(Precise);
            double scale = box.Min.DistanceTo(box.Max) * area;
            return Math.Abs(volumeAfter - volumeBefore) <= tolerance * area + Rounding * scale;
        }
        catch (Exception e) when (e is UnconfirmedMeasureException || Refusal.IsFailure(e))
        {
            return false;
        }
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
