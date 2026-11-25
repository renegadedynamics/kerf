// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf: whether a face's surface folds back on itself, which the validity check doesn't look for (decision 1742 and this
/// branch's): a loft that turns its sections over between them crosses itself and holds the wrong volume, yet every edge
/// lies on its faces. A smooth surface's normal turns smoothly; where the surface folds, the cross product of its
/// derivatives passes through zero and comes back the other way, so the normal turns over at once. Each face that isn't a
/// plane, a cylinder, a cone, a sphere or a torus (none of which folds) is sampled on a grid, three samples to a span of its
/// poles; two neighbouring samples whose normals point more than a right angle apart are bisected, the half that still
/// turns over kept, until they're a millionth of the face apart. A surface that only bends hard there turns by less and
/// less as the samples close in; one that folds still turns over. A point where the derivatives vanish (a loft's apex)
/// has no normal and is passed over.
/// </summary>
/// <remarks>
/// Evidence, not proof: a fold smaller than a grid cell, or two parts of the surface that cross without folding (a loft
/// that winds through itself), isn't seen. It costs a grid of first derivatives per face it samples: about 0.03 to 0.6 ms on
/// open lofts of a few sections, and up to a few milliseconds on a closed loft, whose faces have many poles each.
/// </remarks>
internal static class SurfaceFolds
{
    // The most samples across each direction of a face: a closed loft's faces, of many poles each, cost the most to sample
    private const int Grid = 25;

    // How many times a pair whose normals turn over is halved: a grid's 1/24 of the face then shrinks to 1/24 / 2^15
    private const int Halvings = 15;

    // The share of each side of a face's parameter box left out at each end
    private const double Inset = 1e-4;

    /// <summary>
    /// Where the first face of <paramref name="shape"/> found to fold does, as the face's number among its faces (from 1) and
    /// the point; null if none does.
    /// </summary>
    public static (int Face, Point3D At)? Find(in Shape shape)
    {
        int index = 0;
        for (Explorer faces = new(shape, ShapeType.Face); faces.More(); faces.Next())
        {
            index++;
            Face face = ShapeCasts.Face(faces.Current());
            // Unplaced: a placement turns the normals alike, which doesn't change whether neighbours turn over
            Surface? surface = Tool.Surface(face, out Placement placement);
            Surface basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface!;
            // A plane, a cylinder, a cone, a sphere and a torus don't fold
            if (surface is null || basis is ElementarySurface)
            {
                continue;
            }

            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!(u1 > u0) || !(v1 > v0) || double.IsInfinity(u1 - u0) || double.IsInfinity(v1 - v0))
            {
                continue;
            }

            (int across, int along) = Samples(basis);
            if (FoldOn(surface, u0, u1, v0, v1, across, along) is { } at)
            {
                return (index, placement.IsIdentity ? at : at.Transformed(placement.Transformation));
            }
        }

        return null;
    }

    /// <summary>The error for a loft whose surface folds (<see cref="Sweeps.LoftFolds"/>), or null.</summary>
    public static Diagnostic? LoftProblem(in Shape shape)
    {
        if (shape.IsNull || Find(shape) is not { } fold)
        {
            return null;
        }

        string where = string.Create(CultureInfo.InvariantCulture, $"({fold.At.X:G6}, {fold.At.Y:G6}, {fold.At.Z:G6})");
        return Diagnostic.Error(Sweeps.LoftFolds,
            $"The loft's surface folds back on itself: face {fold.Face} turns over near {where}, so the loft crosses itself and "
            + "its volume is wrong. Its sections may be too few or too far apart for a smooth loft between them, or turned so "
            + "that the loft has to twist through itself: more sections, a ruled loft, or sections turned alike may build it.");
    }

    // How many samples across each direction: three to each span of a B-spline's or a Bézier's poles, from 9 to 25; 25 for a
    // surface of another kind. A polynomial patch turns no faster than its poles let it, and a fold is the poles' doing,
    // so a sample a third of a pole span apart finds one that a finer grid would; a few poles cost a few samples
    private static (int U, int V) Samples(Surface surface) => surface switch
    {
        BSplineSurface spline => (Count(spline.UPoleCount), Count(spline.VPoleCount)),
        BezierSurface bezier => (Count(bezier.UPoleCount), Count(bezier.VPoleCount)),
        _ => (Grid, Grid),
    };

    private static int Count(int poles) => Math.Clamp(3 * (poles - 1) + 1, 9, Grid);

    // The first fold of the surface over the box, sampled nu by nv, or null
    private static Point3D? FoldOn(Surface surface, double u0, double u1, double v0, double v1, int nu, int nv)
    {
        var normals = new Vector3D[nu, nv];
        var defined = new bool[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                defined[i, j] = Normal(surface, U(i), V(j), out normals[i, j]);
            }
        }

        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                if (!defined[i, j])
                {
                    continue;
                }

                if (i + 1 < nu && defined[i + 1, j] && normals[i, j].Dot(normals[i + 1, j]) < 0
                    && Confirmed(surface, U(i), V(j), U(i + 1), V(j), normals[i, j], normals[i + 1, j]) is { } across)
                {
                    return across;
                }

                if (j + 1 < nv && defined[i, j + 1] && normals[i, j].Dot(normals[i, j + 1]) < 0
                    && Confirmed(surface, U(i), V(j), U(i), V(j + 1), normals[i, j], normals[i, j + 1]) is { } along)
                {
                    return along;
                }
            }
        }

        return null;

        // The box's edges are left out by a ten-thousandth of it: a face's parameters run to its edges' tolerance past them,
        // and past a cone's apex the surface's other nappe faces the other way, where the face has no area
        double U(int i) => u0 + (u1 - u0) * (Inset + (1 - 2 * Inset) * i / (nu - 1));
        double V(int j) => v0 + (v1 - v0) * (Inset + (1 - 2 * Inset) * j / (nv - 1));
    }

    // Halves the pair (a, b), whose normals turn over, keeping a half that still turns over: the point where it folds, or
    // null if the turn spreads out as the samples close in (a hard bend, not a fold)
    private static Point3D? Confirmed(Surface surface, double ua, double va, double ub, double vb, Vector3D na, Vector3D nb)
    {
        for (int k = 0; k < Halvings; k++)
        {
            double um = 0.5 * (ua + ub), vm = 0.5 * (va + vb);
            if (!Normal(surface, um, vm, out Vector3D nm))
            {
                // The derivatives vanish between normals turned over: the surface pinches there and comes back the other way
                return surface.Value(um, vm);
            }

            if (na.Dot(nm) < 0)
            {
                (ub, vb, nb) = (um, vm, nm);
            }
            else if (nm.Dot(nb) < 0)
            {
                (ua, va, na) = (um, vm, nm);
            }
            else
            {
                return null;
            }
        }

        return surface.Value(0.5 * (ua + ub), 0.5 * (va + vb));
    }

    // The surface's normal at (u, v), unit; false where the derivatives vanish or are parallel, where it has none
    private static bool Normal(Surface surface, double u, double v, out Vector3D normal)
    {
        surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D cross = du.Crossed(dv);
        double size = du.Magnitude * dv.Magnitude;
        if (!(size > 0) || !(cross.Magnitude > 1e-12 * size))
        {
            normal = default;
            return false;
        }

        normal = cross / cross.Magnitude;
        return true;
    }
}
