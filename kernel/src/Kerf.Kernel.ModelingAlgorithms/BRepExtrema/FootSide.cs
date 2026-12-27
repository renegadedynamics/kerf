// Kerf: which side of a face's boundary a foot of a distance lies (not a port of an OCCT file; decisions 3472 and 3473).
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
    /// <summary>A classifier for a distance's feet: its rays keep off the boundary's corners (decision 3472).</summary>
    public static FaceClassifier Classifier() => new() { AvoidCorners = true };

    /// <summary>An explorer for <see cref="FaceClassifier"/>'s base, as <see cref="Classifier"/>'s.</summary>
    public static FaceExplorer Explorer(in Face face) => new(face) { AvoidCorners = true };

    /// <summary>
    /// How near the boundary, in the face's parameters, a foot is on it (decision 3473): what 1e-7 of length comes to there,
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

    /// <summary>
    /// Kerf (decision 87408): a face's extent in a closed surface's parameters where it is more than one turn. An extremum gives
    /// a foot in one turn only, and such a face, whose seam steps round it, may hold the foot a turn on: a hole's wall joined by
    /// a clean from pieces whose seams differed read as 0.04 from points on it.
    /// </summary>
    internal sealed class Turns
    {
        // No face is known to need more than two; one whose curves ran away isn't followed round (as decision 2824)
        private const int Most = 8;

        private static readonly Turns One = new();
        private double _u0, _u1, _v0, _v1, _aroundU, _aroundV;

        /// <summary>Whether the face is wider than one turn.</summary>
        public bool Any => _aroundU > 0 || _aroundV > 0;

        public static Turns Of(in Face face)
        {
            var surface = new FaceSurfaceAdaptor(face, false);
            if (surface.GetType() == SurfaceKind.OtherSurface || !(surface.IsUPeriodic || surface.IsVPeriodic))
            {
                return One;
            }

            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            double Around(bool closed, double period, double width) => closed && width > period * (1 + 1e-9) && width <= Most * period ? period : 0;
            return new Turns
            {
                _u0 = u0, _u1 = u1, _v0 = v0, _v1 = v1,
                _aroundU = Around(surface.IsUPeriodic, surface.IsUPeriodic ? surface.UPeriod() : 0, u1 - u0),
                _aroundV = Around(surface.IsVPeriodic, surface.IsVPeriodic ? surface.VPeriod() : 0, v1 - v0),
            };
        }

        /// <summary>The same point of the surface at its other parameters within the face's extent.</summary>
        public IEnumerable<Point2D> From(Point2D at)
        {
            if (!Any)
            {
                yield break;
            }

            var (fromU, toU) = Range(at.X, _u0, _u1, _aroundU);
            var (fromV, toV) = Range(at.Y, _v0, _v1, _aroundV);
            for (int i = fromU; i <= toU; i++)
            {
                for (int j = fromV; j <= toV; j++)
                {
                    if (i != 0 || j != 0)
                    {
                        yield return new Point2D(at.X + i * _aroundU, at.Y + j * _aroundV);
                    }
                }
            }
        }

        private static (int From, int To) Range(double at, double first, double last, double period) =>
            period > 0 && Math.Abs(at - first) <= 2 * Most * period
                ? ((int)Math.Ceiling((first - at) / period - 1e-9), (int)Math.Floor((last - at) / period + 1e-9)) : (0, 0);
    }

    /// <summary>As above, for a face whose surface's adaptor isn't at hand.</summary>
    public static double Tolerance(in Face face) => Tolerance(face, new FaceSurfaceAdaptor(face, false));
}
