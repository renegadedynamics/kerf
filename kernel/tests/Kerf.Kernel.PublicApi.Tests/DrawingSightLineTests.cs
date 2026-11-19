// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Hidden-line drawings judged against the shape they draw (unit 19K): OCCT #1699's outlines against the face's
/// silhouette, measured by sight lines through each outline's points.
/// </summary>
public class DrawingSightLineTests
{
    // The face of OCCT #1699 (its attachment's face_stored.brep): a rational B-spline surface of revolution trimmed by its
    // parameter box, about 27 across, seen along -X as the issue sees it, normal to its axis
    private static readonly Camera AlongMinusX = Camera.Along(new Direction3D(-1, 0, 0), Direction3D.UnitZ);

    // How far the line of sight through a drawn point passes from the shape: 0 on its silhouette or in front of it
    private static double OffSilhouette(Shape shape, Camera camera, Point2D p)
    {
        Frame3D f = camera.ViewFrame;
        Point3D at = f.Location + new Vector3D(f.XDirection.X, f.XDirection.Y, f.XDirection.Z) * p.X
                                + new Vector3D(f.YDirection.X, f.YDirection.Y, f.YDirection.Z) * p.Y;
        Vector3D z = new Vector3D(f.Direction.X, f.Direction.Y, f.Direction.Z) * 100;
        Edge sight = ShapeFactory.Line(at - z, at + z).Value;
        return shape.Distance(sight).Value.Value;
    }

    // How many times a curve turns back along its own path, sampled 4000 times: 0 for a curve that never reverses
    private static int Reversals(Curve2D curve)
    {
        double u0 = curve.FirstParameter, u1 = curve.LastParameter;
        int count = 0;
        Point2D p0 = curve.Evaluate(u0), p1 = curve.Evaluate(u0 + (u1 - u0) / 4000);
        for (int i = 2; i <= 4000; i++)
        {
            Point2D p2 = curve.Evaluate(u0 + (u1 - u0) * i / 4000);
            Vector2D a = p1 - p0, b = p2 - p1;
            if (a.Magnitude > 1e-12 && b.Magnitude > 1e-12 && a.Dot(b) < -0.5 * a.Magnitude * b.Magnitude)
            {
                count++;
            }

            (p0, p1) = (p1, p2);
        }

        return count;
    }

    [Fact]
    public void OCCT_1699_outlines_follow_the_silhouette_and_never_run_back()
    {
        // Natively, and in Kerf before 19K, two of the three outlines are fits that run back on themselves (0.63, 0.14
        // and 0.34 deep) and leave the surface by up to 3.4e-2, a success. Now a fit that doesn't follow the line walked
        // on the face is the polyline through the walked points, within their chords' sagitta of the silhouette.
        Shape face = Fixtures.Named("occt1699-face");
        LineDrawing drawing = face.ProjectLines(AlongMinusX).Value;
        DrawnEdge[] outlines = [.. drawing.Edges.Where(e => e.Kind == LineKind.Outline)];
        Assert.NotEmpty(outlines);
        Assert.All(outlines, e => Assert.Equal(0, Reversals(e.Curve)));

        double worst = 0;
        foreach (DrawnEdge e in outlines)
        {
            for (int i = 0; i <= 4; i++)
            {
                worst = Math.Max(worst, OffSilhouette(face, AlongMinusX, e.Curve.Evaluate(e.Curve.FirstParameter + (e.Curve.LastParameter - e.Curve.FirstParameter) * i / 4)));
            }
        }

        // 2.8e-3 measured, the walked points' chords; the fit natively 2.1e-2
        Assert.True(worst < 5e-3, $"an outline is {worst} off the silhouette");
    }
}
