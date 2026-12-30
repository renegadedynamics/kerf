// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// The wall that stays, inwards, in the corner between two flat openings with a round between them (decision 89314). Each is carried out
/// apart, straight from the hollow beneath it (decision 75003), so where a point is within the thickness of both planes neither reaches
/// it, however far it is from every face kept.
/// </summary>
/// <remarks>
/// A point near an opening is in what is carried out there if, taken straight in from the opening to the thickness, it is in the hollow, or
/// in what is carried out from an opening that shares an edge with this one. It isn't in the hollow where it is within the thickness of
/// another opening with a round between. Only of points past the walls of every face kept: no face kept lies between such a point and
/// an opening nearer than the thickness, so the way in and out is through the solid.
/// </remarks>
internal sealed class OffsetCorners
{
    // The sine of the angle under which two openings' planes are taken for level: they have no corner
    private const double Level = 0.05;

    private readonly (Point3D On, Vector3D Out, FaceSurfaceAdaptor Surface, FClass2d Inside)[] _lids;
    private readonly bool[,] _rounded;
    private readonly double _asked;

    private OffsetCorners((Point3D On, Vector3D Out, FaceSurfaceAdaptor Surface, FClass2d Inside)[] lids, bool[,] rounded, double asked) => (_lids, _rounded, _asked) = (lids, rounded, asked);

    /// <summary>The corners of a wall inwards, or null where no two flat openings have a round between them.</summary>
    public static OffsetCorners? Of(IReadOnlyCollection<Face> openings, IReadOnlyCollection<Face> kept, double asked)
    {
        Face[] flat = [.. openings.Where(static o => new FaceSurfaceAdaptor(o, false).GetType() == SurfaceKind.Plane)];
        // 75003 leaves a solid with an opening that isn't flat to the engine
        if (flat.Length is < 2 or > 30 || flat.Length < openings.Count)
        {
            return null;
        }
        HashSet<Shape>[] rounds = [.. flat.Select(o => new HashSet<Shape>(OffsetWalls.Smooth(kept, [o]).Select(static f => (Shape)f), ShapeComparer.Same))],
                         edges = [.. flat.Select(static o => new HashSet<Shape>(o.AllEdges().Select(static e => (Shape)e), ShapeComparer.Same))];
        var lids = new (Point3D On, Vector3D Out, FaceSurfaceAdaptor Surface, FClass2d Inside)[flat.Length];
        for (int i = 0; i < flat.Length; i++)
        {
            FaceSurfaceAdaptor surface = new(flat[i], false);
            Point3D on = flat[i].AllVertices().First().Point;
            if (OffsetWalls.Normal(flat[i], on) is not { } away)
            {
                return null;
            }
            lids[i] = (on, away, surface, new FClass2d(flat[i], Tolerances.Linear));
        }
        var rounded = new bool[flat.Length, flat.Length];
        bool any = false;
        for (int i = 0; i < flat.Length; i++)
        {
            for (int j = 0; j < i; j++)
            {
                rounded[i, j] = rounded[j, i] = rounds[i].Overlaps(rounds[j]) && !edges[i].Overlaps(edges[j]) && lids[i].Out.Cross(lids[j].Out).Magnitude > Level;
                any |= rounded[i, j];
            }
        }
        return any ? new OffsetCorners(lids, rounded, asked) : null;
    }

    /// <summary>
    /// Whether a point past the walls of every face kept is in the wall between openings, straight beneath both: behind their planes alone it isn't.
    /// A point less than <paramref name="allowed"/> clear of that wall counts as in it.
    /// </summary>
    public bool Holds(Point3D p, double allowed) => Holds(p, _asked + allowed, 0);

    // Whether no way leads out through any opening it is near but those it was taken in from
    private bool Holds(Point3D p, double thick, int from)
    {
        bool near = false;
        for (int i = 0; i < _lids.Length; i++)
        {
            double depth = Depth(i, p);
            if ((from & (1 << i)) != 0 || !(depth > -Tolerances.Linear && depth < thick) || !Beneath(i, p))
            {
                continue;
            }
            near = true;
            Point3D within = p - _lids[i].Out * (thick - depth);
            if (!IsShut(i, p, within, thick) && !Holds(within, thick, from | (1 << i)))
            {
                return false;
            }
        }
        return near;
    }

    // Whether a point taken in from an opening is within the thickness of another with a round between, and it or where it came from is beneath that one
    private bool IsShut(int lid, Point3D p, Point3D within, double thick)
    {
        for (int j = 0; j < _lids.Length; j++)
        {
            if (_rounded[lid, j] && Depth(j, within) is var depth && depth > -Tolerances.Linear && depth < thick - 1e-9 && (Beneath(j, within) || Beneath(j, p)))
            {
                return true;
            }
        }
        return false;
    }

    private double Depth(int lid, Point3D p) => (_lids[lid].On - p).Dot(_lids[lid].Out);

    // Whether the nearest point of an opening's plane is in the opening
    private bool Beneath(int lid, Point3D p)
    {
        CoordinateSystem at = _lids[lid].Surface.Plane().CoordinateSystem;
        Vector3D to = p - at.Origin;
        return _lids[lid].Inside.Perform(new Point2D(to.Dot(at.XDirection), to.Dot(at.YDirection))) != Containment.Out;
    }
}
