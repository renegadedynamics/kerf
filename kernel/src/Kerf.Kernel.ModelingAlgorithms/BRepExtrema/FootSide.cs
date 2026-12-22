// Kerf: which side of a face's boundary a foot of a distance lies (not a port of an OCCT file; decisions 89552 and 89553).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf: how a distance tells whether a foot on a face's surface is inside the face. A foot taken for inside where it isn't
/// makes the distance short, and one taken for on the boundary where it's inside makes it long (the boundary's own distance
/// is its edges').
/// </summary>
internal static class FootSide
{
    /// <summary>A classifier for a distance's feet: its rays keep off the boundary's corners (decision 89552).</summary>
    public static FaceClassifier Classifier() => new() { AvoidCorners = true };

    /// <summary>An explorer for <see cref="FaceClassifier"/>'s base, as <see cref="Classifier"/>'s.</summary>
    public static FaceExplorer Explorer(in Face face) => new(face) { AvoidCorners = true };

    /// <summary>
    /// How near the boundary, in the face's parameters, a foot is on it (decision 89553): what 1e-7 of length comes to there,
    /// in the direction it comes to least, and never more than the face's tolerance. OCCT compares the face's tolerance, a
    /// length, with a distance in parameters: on a sphere of radius 30, a face tolerance of 0.01 put every foot within
    /// 0.3 of the boundary on it, and a point on the face read as 0.27 from it.
    /// </summary>
    public static double Tolerance(in Face face, SurfaceAdaptorBase surface)
    {
        double own = Tool.Tolerance(face), length = Math.Min(own, global::Kerf.Engine.Foundation.Precision.Confusion());
        var (u, v) = Resolution(face, surface, length);
        double resolution = Math.Min(u, v);
        return resolution > 0 ? Math.Min(own, resolution) : length;
    }

    /// <summary>
    /// What a length comes to in each of the surface's parameters. An offset surface's adaptor gives its basis's, which is
    /// too much where the offset is the larger of the two (a cylinder of 1 offset by 9 runs ten times as far a radian): it is
    /// taken from the offset's own speeds, at points over the face, where those are more.
    /// </summary>
    public static (double U, double V) Resolution(in Face face, SurfaceAdaptorBase surface, double length)
    {
        double u = surface.UResolution(length), v = surface.VResolution(length);
        if (surface.GetType() != SurfaceKind.OffsetSurface)
        {
            return (u, v);
        }

        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (!(Math.Max(Math.Max(Math.Abs(u0), Math.Abs(u1)), Math.Max(Math.Abs(v0), Math.Abs(v1))) < global::Kerf.Engine.Foundation.Precision.Infinite()))
        {
            return (u, v);
        }

        for (int i = 0; i <= 4; i++)
        {
            for (int j = 0; j <= 4; j++)
            {
                surface.D1(u0 + 0.25 * i * (u1 - u0), v0 + 0.25 * j * (v1 - v0), out _, out Vector3D du, out Vector3D dv);
                u = Math.Min(u, length / Math.Max(du.Magnitude, 1e-300));
                v = Math.Min(v, length / Math.Max(dv.Magnitude, 1e-300));
            }
        }

        return (u, v);
    }

    /// <summary>As above, for a face whose surface's adaptor isn't at hand.</summary>
    public static double Tolerance(in Face face) => Tolerance(face, new FaceSurfaceAdaptor(face, false));
}
