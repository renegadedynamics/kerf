// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Flat faces moved exactly level with a face of the solid that looks the same way and that they then touch (a step brought up to the
/// next, a pocket's floor to the top it was sunk from): the two become one face, and the walls between them go (decision 86602).
/// </summary>
/// <remarks>
/// Only where every face beside a moved one runs straight along its normal, so that it sweeps a prism on the way. The prism is fused to the
/// solid, or cut from it, and the faces it carries on are merged with it. The result is taken only if the volume changed by just the prism's:
/// then the prism lay wholly outside the solid, or wholly inside it, and the solid and it together are what the move makes. Nor is it taken
/// if a face that isn't beside a moved one, or level with it, lost or gained by it, or if the prism stands across an opening it passed.
/// </remarks>
internal static class MovedLevel
{
    private static readonly MassOptions Precise = new() { Tolerance = 1e-10 };

    /// <summary>The solid with its faces moved, and its history; null where no face comes level with another so, or it isn't shown right.</summary>
    public static (Solid Solid, History History)? Make(Shape solid, List<Face> moved, double distance)
    {
        var planes = new List<(Face Face, Vector3D Normal)>();
        foreach (Face face in moved)
        {
            if (MovedFacesMeet.FlatNormal(face) is not { } normal)
            {
                return null;
            }
            planes.Add((face, normal));
        }
        var still = new List<(Face Face, Vector3D Normal)>();
        foreach (Face face in solid.AllFaces())
        {
            if (!planes.Any(m => m.Face.IsSame(face)) && MovedFacesMeet.FlatNormal(face) is { } normal)
            {
                still.Add((face, normal));
            }
        }
        bool IsLevel(Face face, (Face Face, Vector3D Normal) m) =>
            still.Any(f => f.Face.IsSame(face) && LevelAt(f, m, distance) is { } at && Math.Abs(at - distance) <= Tolerances.Linear);
        double[] levels = [.. planes.SelectMany(m => still.Select(f => LevelAt(f, m, distance))).OfType<double>()];
        // Not past the level of one of them on the way: a slot's floor raised past the floor it is sunk in would stand as a post
        if (!levels.Any(at => Math.Abs(at - distance) <= Tolerances.Linear)
            || levels.Any(at => Math.Abs(at) > Tolerances.Linear && Math.Abs(at) < Math.Abs(distance) - Tolerances.Linear))
        {
            return null;
        }
        var neighbours = new FilletLimits.Neighbours(solid);
        for (int i = 0; i < moved.Count; i++)
        {
            if (!MovedFacesMeet.Straight(moved[i], neighbours) || moved.Skip(i + 1).Any(o => MovedFacesMeet.SharesVertex(moved[i], o)))
            {
                return null;
            }
        }

        Shape made = solid;
        var history = new History();
        var prisms = new List<Shape>();
        double volume = MeasureOperations.IntegrateVolumeOrThrow(solid, Precise), swept = 0;
        foreach ((Face face, Vector3D normal) in planes)
        {
            if (!face.Extrude(normal * distance).TryGetValue(out ShapeWithHistory<Shape>? prism)
                || !(distance > 0 ? made.Fuse(prism.Shape) : made.Cut(prism.Shape)).TryGetValue(out ShapeWithHistory<Shape>? next))
            {
                return null;
            }
            swept += MeasureOperations.IntegrateVolumeOrThrow(prism.Shape, Precise);
            prisms.Add(prism.Shape);
            made = next.Shape;
            history.Merge(next.History.ToEngine(), keepsMakers: true);
        }
        if (made.AllSolids().Length != 1)
        {
            return null;
        }
        // Only the faces beside the moved ones, and those they come level with, have more or less of them than they had
        foreach ((Face face, _) in still.Concat(solid.AllFaces().Where(static f => MovedFacesMeet.FlatNormal(f) is null).Select(static f => (f, default(Vector3D)))))
        {
            if (moved.Any(m => MovedFacesMeet.SharesVertex(m, face)) || planes.Any(m => IsLevel(face, m)))
            {
                continue;
            }
            Shape[] parts = [.. history.Modified(face)];
            double area = MeasureOperations.IntegrateAreaOrThrow(face, Precise);
            if (history.IsRemoved(face) || parts.Length > 0 && Math.Abs(parts.Sum(static p => MeasureOperations.IntegrateAreaOrThrow(p, Precise)) - area) > 1e-8 * area)
            {
                return null;
            }
        }

        // Merged only where a prism has a part in it: any other edge or corner between faces that run into each other was the solid's own
        var unify = new UnifySameDomain(made);
        var together = new FilletLimits.Neighbours(made);
        BoundingBox[] boxes = [.. prisms.Select(static p => p.BoundsOrThrow(optimal: false))];
        foreach (Shape part in made.AllEdges().Select(static e => (Shape)e).Concat(made.AllVertices().Select(static v => (Shape)v)))
        {
            // (a seam is no edge between faces, and a face kept from losing its seam can't be merged)
            if (!(part.Type == ShapeKind.Edge && together.Faces(ShapeCasts.Edge(part)).Count == 1) && !OnPrism(part))
            {
                unify.KeepShape(part);
            }
        }
        unify.Build();
        made = unify.Shape();
        if (made.AllSolids() is not { Length: 1 } solids || unify.History() is not { } merged
            || !(Math.Abs(Math.Abs(MeasureOperations.IntegrateVolumeOrThrow(solids[0], Precise) - volume) - swept) <= 1e-9 * (volume + swept)))
        {
            return null;
        }
        history.Merge(merged, keepsMakers: true);
        // A face that is none of the solid's own must run on from one beside a moved face. Else a prism stands across an opening it passed,
        // as a rod does where a bore's end is moved out to the block's side past a bore across it
        HashSet<Shape> known = new(ShapeHasher.Instance);
        foreach (Face face in solid.AllFaces())
        {
            known.Add(face);
            known.UnionWith(history.Modified(face));
        }
        Face[] beside = [.. solid.AllFaces().Where(f => !moved.Any(m => m.IsSame(f)) && moved.Any(m => MovedFacesMeet.SharesVertex(m, f)))];
        foreach (Face face in solids[0].AllFaces())
        {
            if (!known.Contains(face) && !(PointOf(face) is { } on && MovedFacesMeet.Outward(face, on) is { } out1
                                           && beside.Any(f => LiesOn(f, on) && MovedFacesMeet.Outward(f, on) is { } out2 && out1.Dot(out2) > 0)))
            {
                return null;
            }
        }
        // Each moved face is the one now over its place
        Face[] now = [.. solids[0].AllFaces()];
        Vertex[] corners = [.. solids[0].AllVertices()];
        foreach ((Face face, Vector3D normal) in planes)
        {
            if (PointOf(face) is not { } inside)
            {
                return null;
            }
            Point3D there = inside + normal * distance;
            Face[] over = [.. now.Where(f => MovedFacesMeet.FlatNormal(f) is { } n && n.Dot(normal) > 1 - 1e-12 && LooseFaces.IsOn(f, there, Tolerances.Linear) == true)];
            if (over.Length != 1)
            {
                return null;
            }
            history.ReplaceModified(face, over[0]);
            // So is each corner of it that a corner is over: a block's own, which the step cut off and the prism's brings back
            foreach (Vertex corner in face.AllVertices())
            {
                Point3D to = corner.Point + normal * distance;
                if (!corners.Any(c => c.IsSame(corner) || history.Modified(corner).Any(m => m.IsSame(c)))
                    && corners.Where(c => c.Point.DistanceTo(to) <= Tolerances.Linear).ToArray() is [var image])
                {
                    history.ReplaceModified(corner, image);
                }
            }
        }
        return (solids[0], history);

        bool OnPrism(Shape part)
        {
            Point3D at;
            if (part.Type == ShapeKind.Vertex)
            {
                at = ShapeCasts.Vertex(part).Point;
            }
            else
            {
                Edge edge = ShapeCasts.Edge(part);
                if (edge.IsDegenerate)
                {
                    return false;
                }
                var curve = new EdgeCurveAdaptor(edge);
                at = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            }
            for (int i = 0; i < prisms.Count; i++)
            {
                BoundingBox box = boxes[i];
                const double near = 2 * Tolerances.Linear;
                if (at.X >= box.Minimum.X - near && at.X <= box.Maximum.X + near && at.Y >= box.Minimum.Y - near && at.Y <= box.Maximum.Y + near
                    && at.Z >= box.Minimum.Z - near && at.Z <= box.Maximum.Z + near
                    && prisms[i].AllFaces().Any(f => LooseFaces.IsOn(f, at, near) != false))
                {
                    return true;
                }
            }
            return false;
        }
    }

    // How far on its way a moved face comes level with a face that looks the same way, their boxes touching there; null where it doesn't
    private static double? LevelAt((Face Face, Vector3D Normal) still, (Face Face, Vector3D Normal) moved, double distance)
    {
        (Face face, Vector3D normal) = moved;
        if (!(still.Normal.Dot(normal) > 1 - 1e-12))
        {
            return null;
        }
        double at = new Vector3D(new FaceSurfaceAdaptor(face).Plane().Origin, new FaceSurfaceAdaptor(still.Face).Plane().Origin).Dot(normal);
        if (at * Math.Sign(distance) < -Tolerances.Linear || Math.Abs(at) > Math.Abs(distance) + Tolerances.Linear)
        {
            return null;
        }
        BoundingBox box = ((Shape)face).Moved(Transform3D.Translation(normal * at)).BoundsOrThrow(optimal: false);
        return box.Intersects(still.Face.BoundsOrThrow(optimal: false)) ? at : null;
    }

    // Whether a point lies on a flat or a cylindrical face's surface, carried on
    private static bool LiesOn(Face face, Point3D at)
    {
        var surface = new FaceSurfaceAdaptor(face);
        return surface.GetType() switch
        {
            SurfaceKind.Plane => Math.Abs(new Vector3D(surface.Plane().Origin, at).Dot(surface.Plane().Axis.Direction)) <= Tolerances.Linear,
            SurfaceKind.Cylinder => Math.Abs(new Vector3D(surface.Cylinder().Axis.Origin, at).Cross(new Vector3D(surface.Cylinder().Axis.Direction)).Magnitude - surface.Cylinder().Radius) <= Tolerances.Linear,
            _ => false,
        };
    }

    // A point inside a face, clear of its edges where one is found
    internal static Point3D? PointOf(Face face)
    {
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Surface surface = Tool.Surface(face)!;
        Point3D? any = null;
        foreach (int parts in new[] { 5, 24 })
        {
            for (int i = 0; i < parts * parts; i++)
            {
                double u = u0 + (u1 - u0) * (i % parts + 0.47) / parts, v = v0 + (v1 - v0) * (i / parts + 0.53) / parts;
                Point3D p = surface.Value(u, v);
                if (!On(p))
                {
                    continue;
                }
                double du = (u1 - u0) * 1e-3, dv = (v1 - v0) * 1e-3;
                if (On(surface.Value(u - du, v)) && On(surface.Value(u + du, v)) && On(surface.Value(u, v - dv)) && On(surface.Value(u, v + dv)))
                {
                    return p;
                }
                any ??= p;
            }
        }
        return any;

        bool On(Point3D p) => LooseFaces.IsOn(face, p, Tolerances.Linear) == true;
    }
}
