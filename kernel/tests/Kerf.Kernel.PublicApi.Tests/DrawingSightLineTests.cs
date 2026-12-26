// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Fillets;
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
        Point3D at = f.Origin + new Vector3D(f.XDirection.X, f.XDirection.Y, f.XDirection.Z) * p.X
                                + new Vector3D(f.YDirection.X, f.YDirection.Y, f.YDirection.Z) * p.Y;
        Vector3D z = new Vector3D(f.ZDirection.X, f.ZDirection.Y, f.ZDirection.Z) * 100;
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

    private static readonly Camera[] Axes =
    [
        Camera.Along(new Direction3D(1, 0, 0), Direction3D.UnitZ), Camera.Along(new Direction3D(-1, 0, 0), Direction3D.UnitZ),
        Camera.Along(new Direction3D(0, 1, 0), Direction3D.UnitZ), Camera.Along(new Direction3D(0, -1, 0), Direction3D.UnitZ),
        Camera.Along(new Direction3D(0, 0, 1), Direction3D.UnitY), Camera.Along(new Direction3D(0, 0, -1), Direction3D.UnitY),
        Camera.Isometric, Camera.Along(new Direction3D(1, 1, -1), Direction3D.UnitZ),
    ];

    private static readonly DrawingOptions Checked = new() { CheckVisibility = true };

    // The depth of the point of an edge on the line of sight through p, towards the eye (the view frame's Z)
    private static double Depth(Shape edge, Camera camera, Point2D p)
    {
        Frame3D f = camera.ViewFrame;
        Vector3D z = new(f.ZDirection.X, f.ZDirection.Y, f.ZDirection.Z);
        Point3D at = f.Origin + new Vector3D(f.XDirection.X, f.XDirection.Y, f.XDirection.Z) * p.X
                                + new Vector3D(f.YDirection.X, f.YDirection.Y, f.YDirection.Z) * p.Y;
        DistanceResult d = edge.Distance(ShapeFactory.Line(at - z * 100, at + z * 100).Value).Value;
        Assert.True(d.Value < 1e-5);
        return (d.Solutions[0].PointOnA - at).Dot(z);
    }

    [Fact]
    public void OCCT_575_the_far_edges_under_their_mirror_images_are_hidden()
    {
        // OCCT #575's part (its attachment's 1sample.brep) is symmetric about x = 0. Seen along +X, natively and in Kerf
        // before 19M, two edges on its far side, each under its mirror image on the boundary between two faces in front,
        // were drawn visible 11 to 12.5 behind the near side (decision 2649): each face hides alone, and the edge is
        // under its boundary. Now each is hidden, its mirror image visible, and the check passes in all eight views
        Shape part = Fixtures.Named("occt575-part");
        Assert.All(Axes, camera => Assert.True(part.ProjectLines(camera, Checked).IsSuccess));

        Camera camera = Axes[0];
        LineDrawing drawing = part.ProjectLines(camera).Value;
        foreach (Point2D start in new[] { new Point2D(-0.909982, -7.733640), new Point2D(-23.364581, -8.686732) })
        {
            DrawnEdge[] pair = [.. drawing.Edges.Where(e => e.Kind == LineKind.Sharp && (e.Start - start).Magnitude < 1e-5 && (e.End - e.Start).Magnitude > 0.2)];
            Assert.Equal(2, pair.Length);
            DrawnEdge visible = Assert.Single(pair, e => e.IsVisible), hidden = Assert.Single(pair, e => !e.IsVisible);

            // By a line of sight through the middle: the hidden one is behind the visible one, with the part's solid
            // between them (the line enters it at the near edge and leaves at the far one)
            Point2D middle = hidden.Curve.Evaluate((hidden.Curve.FirstParameter + hidden.Curve.LastParameter) / 2);
            double near = Depth(visible.Source, camera, middle), far = Depth(hidden.Source, camera, middle);
            Assert.True(near - far > 9, $"{near} {far}");
            Frame3D f = camera.ViewFrame;
            Vector3D z = new(f.ZDirection.X, f.ZDirection.Y, f.ZDirection.Z);
            Point3D at = f.Origin + new Vector3D(f.XDirection.X, f.XDirection.Y, f.XDirection.Z) * middle.X
                                    + new Vector3D(f.YDirection.X, f.YDirection.Y, f.YDirection.Z) * middle.Y;
            for (int k = 1; k <= 3; k++)
            {
                Assert.Equal(Containment.In, part.ClassifyPoint(at + z * (far + (near - far) * k / 4)).Value);
            }
        }
    }

    [Fact]
    public void OCCT_1699_the_face_seen_along_plus_X_fails_the_check_and_carries_the_drawing()
    {
        // OCCT #1699's face seen along +X (19K looked along -X): an edge of its boundary is drawn visible with the face in
        // front of it, a wrong drawing none of 19M's fixes reaches; the sight-line check sees it, and the drawing is a
        // failure that carries it
        Shape face = Fixtures.Named("occt1699-face");
        Camera camera = Axes[0];
        Result<LineDrawing> checkedDrawing = face.ProjectLines(camera, Checked);
        Assert.True(checkedDrawing.IsFailure);
        Assert.Equal(DrawingDiagnostics.VisibilityWrong, checkedDrawing.Error!.Code);
        Assert.True(checkedDrawing.TryGetInvalid(out LineDrawing? drawing));

        // Unchecked (the default) it is the same drawing, a success, as before 19K
        Result<LineDrawing> plain = face.ProjectLines(camera);
        Assert.True(plain.IsSuccess);
        Assert.Equal(plain.Value!.Edges.Select(e => (e.Kind, e.IsVisible, e.Start, e.End)),
                     drawing!.Edges.Select(e => (e.Kind, e.IsVisible, e.Start, e.End)));
    }

    [Theory]
    [InlineData(10, 8, 0)]
    [InlineData(38, 5, 50)]
    public void Lines_that_lie_on_lines_rightly_visible_pass_the_check(double upright, double across, double at)
    {
        // Issue 270: from above, the far rim of an upright pipe and the lower half of the curve a crossing pipe meets it in
        // lie on its near rim, and were called wrong though the page was right (decision 87614)
        Solid post = Primitives.Cylinder(upright, 60, new Frame3D(new Point3D(0, 0, -30), Direction3D.UnitZ)).Value.Shape;
        Solid bar = Primitives.Cylinder(across, 60, new Frame3D(new Point3D(at - 30, 0, 0), Direction3D.UnitX)).Value.Shape;
        Shape both = post.Fuse(bar).Value.Shape;
        Result<LineDrawing> drawn = both.ProjectLines(Camera.Top, Checked);
        Assert.True(drawn.IsSuccess, drawn.Error?.Message);
    }

    [Theory]
    [InlineData(HiddenLineMethod.Exact)]
    [InlineData(HiddenLineMethod.Polygonal)]
    public void Seams_can_be_left_out(HiddenLineMethod method)
    {
        Solid cylinder = Primitives.Cylinder(10, 20).Value.Shape;
        LineDrawing with = cylinder.ProjectLines(Camera.Right, new DrawingOptions { Method = method }).Value;
        LineDrawing without = cylinder.ProjectLines(Camera.Right, new DrawingOptions { Method = method, IncludeSeams = false }).Value;
        Assert.Contains(with.Edges, e => e.Kind == LineKind.Seam);
        Assert.Equal(with.Edges.Where(e => e.Kind != LineKind.Seam).Select(e => (e.Kind, e.IsVisible, e.Start, e.End)),
                     without.Edges.Select(e => (e.Kind, e.IsVisible, e.Start, e.End)));
    }

    [Fact]
    public void OCCT_472_the_issue_part_passes_the_check_in_eight_views()
    {
        // OCCT #472's part (cutshapeForSplit): 19G's sight lines found pieces drawn hidden with nothing in front along -X
        // and -Y; each lies under a visible edge in front, behind a face seen edge on, and is hidden as a box's bottom
        // edges are under its top's from above. The check, which asks the sight lines beside a line too, agrees
        Shape part = Fixtures.Named("occt472-part");
        Assert.All(Axes, camera => Assert.True(part.ProjectLines(camera, Checked).IsSuccess));
    }

    [Fact]
    public void A_fillet_in_a_counterbore_is_hidden_behind_the_plate()
    {
        // Bento's example 10 (a plate with a hole whose top edge is filleted), from the front and the right. Natively, and
        // in Kerf before 19M, the fillet's outline, a quarter circle inside the hole, was drawn visible with 30 (front)
        // and 40 (right) of the plate in front of it: the outline's fit ends on the plate's top edge tangentially, its
        // end tangent tilted 3.6e-5 into the face, and that end read as entering the face (decision 2651)
        Solid plate = Primitives.Box(80, 60, 10, new Frame3D(new Point3D(-40, -30, -5), Direction3D.UnitZ)).Value.Shape;
        Solid hole = Primitives.Cylinder(15, 10, new Frame3D(new Point3D(0, 0, -5), Direction3D.UnitZ)).Value.Shape;
        Shape cut = plate.Cut(hole).Value.Shape;
        Edge rim = cut.AllEdges().Single(e => e.ToCurve().TryGetCircle(out Circle3D c) && c.Frame.Origin.Z > 4.9);
        Shape part = cut.Fillet([rim], 2).Value.Shape;
        foreach ((Camera camera, double near, int quarters) in new[] { (Axes[2], 30.0, 1), (Axes[0], 40.0, 2) })
        {
            LineDrawing drawing = part.ProjectLines(camera, Checked).Value;
            DrawnEdge[] outlines = [.. drawing.Edges.Where(e => e.Kind == LineKind.Outline)];
            Assert.All(outlines, e => Assert.False(e.IsVisible));
            DrawnEdge[] fillet = [.. outlines.Where(e => Math.Abs(Math.Abs(e.End.X) - 17) < 1e-6 && Math.Abs(e.End.Y - 5) < 1e-6)];
            Assert.Equal(quarters, fillet.Length);

            // Each quarter circle's middle (in the plane through the hole's axis, depth 0) has the plate's near face in
            // front of it, 30 or 40 towards the eye, by a sight line cast here
            Frame3D f = camera.ViewFrame;
            Vector3D z = new(f.ZDirection.X, f.ZDirection.Y, f.ZDirection.Z);
            foreach (DrawnEdge e in fillet)
            {
                Point2D p = e.Curve.Evaluate((e.Curve.FirstParameter + e.Curve.LastParameter) / 2);
                Point3D at = f.Origin + new Vector3D(f.XDirection.X, f.XDirection.Y, f.XDirection.Z) * p.X
                                        + new Vector3D(f.YDirection.X, f.YDirection.Y, f.YDirection.Z) * p.Y;
                ImmutableArray<LineHit> hits = part.Intersect(new Line3D(at - z * 100, f.ZDirection)).Value;
                Assert.Contains(hits, h => Math.Abs(new Vector3D(h.Point.X, h.Point.Y, h.Point.Z).Dot(z) - near) < 1e-6);
            }
        }
    }

    [Fact]
    public void Ordinary_drawings_pass_the_check()
    {
        // A plate with a hole, and one forty times thinner: its hidden edges 0.25 behind the face in front
        Solid plate = Primitives.Box(60, 40, 10).Value.Shape;
        Solid thin = Primitives.Box(60, 40, 0.25).Value.Shape;
        Solid hole = Primitives.Cylinder(8, 10, new Frame3D(new Point3D(30, 20, 0), Direction3D.UnitZ)).Value.Shape;
        foreach (Solid s in new[] { plate, thin })
        {
            Shape cut = s.Cut(hole).Value.Shape;
            Assert.All(Axes, camera => Assert.True(cut.ProjectLines(camera, Checked).IsSuccess));
        }

        Assert.All(Axes, camera => Assert.True(Fixtures.Cylinder().ProjectLines(camera, Checked).IsSuccess));
        Assert.All(Axes, camera => Assert.True(Fixtures.Box().ProjectLines(camera, Checked).IsSuccess));
    }
}
