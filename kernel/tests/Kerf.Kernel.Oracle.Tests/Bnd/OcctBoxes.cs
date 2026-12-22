// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Tool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// A shape's loose box as OCCT 8.0.1 makes it, for the oracle tests that give native an argument a box sets (a mesh's
/// deflection from the shape's size, sample points about it): the recordings were made with OCCT's box, so native's
/// arguments must be OCCT's for the recorded results to answer them. Kerf's box differs from OCCT's on purpose for a
/// torus (decision 2950: OCCT took the tube's cross-section at its eight 45° points, on the circle, and fell short of a
/// tilted torus; Kerf encloses the tube's arc by a circumscribed polygon), so a torus face is bounded here as OCCT bounds
/// it, and every other face, edge and vertex as Kerf bounds them, which is OCCT's way. Where a torus face is met, Kerf's own
/// box of it is checked to hold the face (its optimal box), so the case still fails if Kerf's box goes wrong.
/// </summary>
internal static class OcctBoxes
{
    private const double CosPi4 = 0.70710678118654746;

    private static ReadOnlySpan<double> XMult => [1.0, CosPi4, 0.0, -CosPi4, -1.0, -CosPi4, 0.0, CosPi4];

    private static ReadOnlySpan<double> YMult => [0.0, CosPi4, 1.0, CosPi4, 0.0, -CosPi4, -1.0, -CosPi4];

    /// <summary>The shape's loose box as OCCT makes it (<c>BRepBndLib::Add</c>), its torus faces bounded as OCCT does.</summary>
    public static Box Box(in Shape theShape, bool useTriangulation = true)
    {
        var aBox = new Box();
        Add(theShape, ref aBox, useTriangulation);
        return aBox;
    }

    /// <summary>As <see cref="Box"/>, added to <paramref name="theBox"/>.</summary>
    public static void Add(in Shape theShape, ref Box theBox, bool useTriangulation)
    {
        var aFree = new List<Shape>();
        for (var aFaces = new Explorer(theShape, ShapeKind.Face); aFaces.More(); aFaces.Next())
        {
            Face aFace = ShapeCasts.Face(aFaces.Current());
            bool aMeshed = useTriangulation && Tool.Triangulation(aFace, out _) is not null;
            if (!aMeshed && Tool.Surface(aFace, out _) is not null)
            {
                var anAdaptor = new FaceSurfaceAdaptor(aFace, false);
                if (anAdaptor.GetType() == SurfaceKind.Torus && anAdaptor.Torus().MajorRadius >= anAdaptor.Torus().MinorRadius)
                {
                    anAdaptor.Initialize(aFace);
                    AddTorus(anAdaptor.Torus(), anAdaptor.FirstUParameter(), anAdaptor.LastUParameter(),
                             anAdaptor.FirstVParameter(), anAdaptor.LastVParameter(), Tool.Tolerance(aFace), ref theBox);
                    HoldsItsFace(aFace);
                    continue;
                }
            }
            Bounds.Add(aFace, ref theBox, useTriangulation);
        }
        // Edges outside the faces and vertices outside the edges, as Bounds.Add takes them
        for (var anEdges = new Explorer(theShape, ShapeKind.Edge, ShapeKind.Face); anEdges.More(); anEdges.Next())
        {
            aFree.Add(anEdges.Current());
        }
        for (var aVertices = new Explorer(theShape, ShapeKind.Vertex, ShapeKind.Edge); aVertices.More(); aVertices.Next())
        {
            aFree.Add(aVertices.Current());
        }
        if (aFree.Count > 0)
        {
            Bounds.Add(Compound.Create(aFree), ref theBox, useTriangulation);
        }
    }

    /// <summary>
    /// OCCT 8.0.1's <c>BndLib::Add</c> for a ring or horn torus's patch: the circles through the cross-section's 45° points
    /// from the eighth below vMin to the one past vMax, each swept over [uMin, uMax] (<c>Compute</c>), then enlarged by
    /// the tolerance. A spindle torus (R &lt; r) OCCT bounded by its world axes; none is met in these suites.
    /// </summary>
    public static void AddTorus(in Torus3D s, double uMin, double uMax, double vMin, double vMax, double tol, ref Box b)
    {
        int fi1, fi2;
        if (vMax < vMin)
        {
            fi1 = (int)Math.Floor(vMax / (Math.PI / 4.0));
            fi2 = (int)Math.Floor(vMin / (Math.PI / 4.0));
        }
        else
        {
            fi1 = (int)Math.Floor(vMin / (Math.PI / 4.0));
            fi2 = (int)Math.Floor(vMax / (Math.PI / 4.0));
        }
        fi2++;
        double ra = s.MajorRadius, ri = s.MinorRadius;
        if (fi2 < fi1)
        {
            return;
        }
        if ((long)fi2 - fi1 >= 8)
        {
            fi2 = fi1 + 7;
        }
        Xyz zDir = s.Axis.Direction.XYZ();
        Xyz locXYZ = s.Origin.XYZ();
        Point3D xd = new(s.XAxis.Direction.XYZ());
        Point3D yd = new(s.YAxis.Direction.XYZ());
        for (int i = fi1; i <= fi2; ++i)
        {
            int idx = ((i % 8) + 8) % 8;
            double radius = ra + ri * XMult[idx];
            Point3D center = new(locXYZ + (ri * YMult[idx]) * zDir);
            BndLib.Compute(uMin, uMax, radius, radius, xd, yd, center, ref b);
        }
        b.Enlarge(tol);
    }

    // Kerf's own loose box of the torus face holds the face (its optimal box): the check this case keeps, as its
    // argument to native is OCCT's
    private static void HoldsItsFace(in Face theFace)
    {
        BoundingBox aLoose = theFace.Bounds(optimal: false).Value, anOptimal = theFace.Bounds(optimal: true).Value;
        double aSlack = 1e-9 * Math.Max(1.0, Math.Max(aLoose.Minimum.DistanceTo(new Point3D(0, 0, 0)), aLoose.Maximum.DistanceTo(new Point3D(0, 0, 0))));
        Assert.True(aLoose.Minimum.X <= anOptimal.Minimum.X + aSlack && aLoose.Minimum.Y <= anOptimal.Minimum.Y + aSlack && aLoose.Minimum.Z <= anOptimal.Minimum.Z + aSlack
                    && aLoose.Maximum.X >= anOptimal.Maximum.X - aSlack && aLoose.Maximum.Y >= anOptimal.Maximum.Y - aSlack && aLoose.Maximum.Z >= anOptimal.Maximum.Z - aSlack,
                    $"Kerf's loose box of a torus face {aLoose.Minimum} .. {aLoose.Maximum} doesn't hold its optimal box {anOptimal.Minimum} .. {anOptimal.Maximum}");
    }
}
