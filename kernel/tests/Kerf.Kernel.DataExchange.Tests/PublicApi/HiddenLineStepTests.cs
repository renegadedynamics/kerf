// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Drawing;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Decision 59004: hidden lines of STEP parts made of B-spline faces. <c>trj3_s1-al-214.stp</c> (OCCT's corpus; 94
/// B-spline faces, no planes) seen from the right shows four thin tabs past the big disc's outline, each a pair of flat
/// B-spline walls seen edge-on with a rim whose near part faces the viewer and whose far part faces away. Nothing is in
/// front of the walls' sides, so they are drawn visible. With upstream's <c>ec0167b409</c> as it stands, the walls are
/// taken as seen edge-on by their poles, the rim as facing away by one edge's midpoint, and their shared edges were
/// hidden from the start: the tabs' sides came out dashed where nothing hides them.
/// </summary>
public class HiddenLineStepTests
{
    private static Shape? Corpus(string file)
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", file);
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return null;
        }

        var shapes = new List<Shape>();
        void Walk(ModelNode node)
        {
            if (node.Shape is { } shape)
            {
                shapes.Add(shape);
            }
            foreach (ModelNode child in node.Children)
            {
                Walk(child);
            }
        }
        Walk(Step.Read(path).Value);
        return shapes.Count == 1 ? shapes[0] : Compound.Create(shapes).AsShape();
    }

    private static double Distance(Point2D p, DrawnEdge edge)
    {
        double best = double.PositiveInfinity;
        double u0 = edge.Curve.FirstParameter, u1 = edge.Curve.LastParameter;
        Point2D a = edge.Curve.Evaluate(u0);
        for (int i = 1; i <= 256; i++)
        {
            Point2D b = edge.Curve.Evaluate(u0 + (u1 - u0) * i / 256);
            Vector2D ab = b - a, ap = p - a;
            double l2 = ab.X * ab.X + ab.Y * ab.Y;
            double t = l2 > 0 ? Math.Clamp((ap.X * ab.X + ap.Y * ab.Y) / l2, 0, 1) : 0;
            best = Math.Min(best, Math.Sqrt(Math.Pow(ap.X - t * ab.X, 2) + Math.Pow(ap.Y - t * ab.Y, 2)));
            a = b;
        }
        return best;
    }

    [Fact]
    public void The_sides_of_thin_tabs_seen_edge_on_are_drawn_visible()
    {
        if (Corpus("trj3_s1-al-214.stp") is not { } part)
        {
            return;
        }

        LineDrawing drawing = DrawingOperations.ProjectLines([part], Camera.Right).Value;
        DrawnEdge[] visible = drawing.Edges.Where(e => e.IsVisible).ToArray();

        // The tabs' walls are at x = ±72.395 and ±74.395, from |y| = 40 to 50 (each tab on one side of the disc)
        foreach (double x in new[] { 72.395, 74.395, -72.395, -74.395 })
        {
            foreach (double y in new[] { 42.0, 45.0, 48.0, -42.0, -45.0, -48.0 })
            {
                var p = new Point2D(x, y);
                Assert.True(visible.Any(e => Distance(p, e) < 1e-3), $"no visible line at ({x}, {y})");
            }
        }
    }
}
