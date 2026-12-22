// Kerf: which side of a face's boundary a foot of a distance lies (not a port of an OCCT file; decisions 89552 and 89553).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf: how a distance tells whether a foot on a face's surface is inside the face. A foot taken for inside where it isn't
/// makes the distance short, and one taken for on the boundary where it's inside makes it long (the boundary's own distance
/// is its edges').
/// </summary>
internal static class FootSide
{
    /// <summary>
    /// How far across a curved face may be for its feet's sides to be sure (decision 89554): 1 km in millimeters. Checked
    /// against an independent count of crossings, parts with every kind of curved face were right to 2.5 km and more, and
    /// some feet were told wrong from 8 km, on cones, tori and splines, and on cylinders from 100 km.
    /// </summary>
    public const double SureAcross = 1e6;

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
        double resolution = Math.Min(surface.UResolution(length), surface.VResolution(length));
        return resolution > 0 ? Math.Min(own, resolution) : length;
    }

    /// <summary>As above, for a face whose surface's adaptor isn't at hand.</summary>
    public static double Tolerance(in Face face) => Tolerance(face, new FaceSurfaceAdaptor(face, false));
}
