// The bridge surface recipe (nsf-design.md, decision 94706): a SurfaceLoft of two faces' edges with a Tangent or Curvature
// end on each face. Its promises are checked here independently of the loft's own report: the surface's normal along each
// edge against the face's, and the curvature of its iso-curve across the gap at each edge against the face's closed form.
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class BridgeSurfaceTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    // A quarter of the cylinder r = 2 about the x axis, x from 0 to 4, from the +y side over to the top: its edge at the top
    // is the line y = 0, z = 2, beyond which the cylinder carries on toward -y, bending down with curvature 1/2
    private static Face Quarter() =>
        Face.FromSurface(new CylindricalSurface(new CoordinateSystem(P(0, 0, 0), new Direction3D(1, 0, 0), new Direction3D(0, 1, 0)), 2),
                         (new Interval(0, Math.PI / 2), new Interval(0, 4))).Value;

    // The plane z = 0 from y = -8 to -5: its edge y = -5 faces the gap
    private static Face Floor() =>
        Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))),
                         (new Interval(0, 4), new Interval(-8, -5))).Value;

    private static Edge EdgeAlong(Face face, Func<Point3D, bool> on) =>
        face.Edges().Single(e => on(e.PositionAt(0)) && on(e.PositionAt(0.5)) && on(e.PositionAt(1)));

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_bridge_surface_between_a_cylinder_and_a_plane_meets_each_tangent_and_with_its_curvature_when_asked(bool curvature)
    {
        var a = Quarter();
        var b = Floor();
        var edgeA = EdgeAlong(a, p => Math.Abs(p.Y) < 1e-9 && Math.Abs(p.Z - 2) < 1e-9);
        var edgeB = EdgeAlong(b, p => Math.Abs(p.Y + 5) < 1e-9 && Math.Abs(p.Z) < 1e-9);
        var made = Operations.SurfaceLoft([Wire.FromEdges([edgeA]).Value, Wire.FromEdges([edgeB]).Value], new ModelLoftOptions
        {
            Start = curvature ? new SectionCondition.Curvature([a]) : new SectionCondition.Tangent([a]),
            End = curvature ? new SectionCondition.Curvature([b]) : new SectionCondition.Tangent([b]),
        });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var face = Assert.Single(made.Value.Surface.Faces());
        var surface = face.AsSurface();
        var (us, vs) = surface.Bounds;

        // Which way crosses the gap: along it the surface runs from y = 0 to y = -5
        double um = 0.5 * (us.Minimum + us.Maximum), vm = 0.5 * (vs.Minimum + vs.Maximum);
        bool acrossV = Math.Abs(surface.Evaluate(um, vs.Minimum).Y - surface.Evaluate(um, vs.Maximum).Y) > 4;
        double worstAngle = 0, worstCurvatureA = 0, worstCurvatureB = 0;
        for (int i = 0; i <= 20; i++)
        {
            foreach (bool atA in (bool[])[true, false])
            {
                double s = (acrossV ? us : vs).Minimum + (acrossV ? us : vs).Length * i / 20;
                var across = acrossV ? vs : us;
                // The end of the across-curve at this edge (whichever end of the range lies on it)
                double e0 = across.Minimum, e1 = across.Maximum;
                var p0 = acrossV ? surface.Evaluate(s, e0) : surface.Evaluate(e0, s);
                double at = (Math.Abs(p0.Y) < 1e-6) == atA ? e0 : e1;
                var d = acrossV ? surface.Derivatives(s, at, 2) : surface.Derivatives(at, s, 2);
                var along = acrossV ? d.DerivativeU : d.DerivativeV;
                var cross = acrossV ? d.DerivativeV : d.DerivativeU;
                var bend = acrossV ? d.DerivativeVV : d.DerivativeUU;
                var p = d.Point;
                // The face's own normal there, in closed form: the cylinder's radial direction, the plane's z
                var faceNormal = atA ? new Vector3D(0, p.Y, p.Z) * (1 / Math.Sqrt(p.Y * p.Y + p.Z * p.Z)) : new Vector3D(0, 0, 1);
                var n = along.Cross(cross);
                double angle = Math.Asin(Math.Min(1, n.Cross(faceNormal).Magnitude / n.Magnitude));
                worstAngle = Math.Max(worstAngle, angle);
                // The across-curve lies in the plane x = const (both edges are along x), so its curvature is the face's
                // normal section's: the cylinder's 1/2, the plane's 0
                double k = cross.Cross(bend).Magnitude / Math.Pow(cross.Magnitude, 3);
                if (atA)
                    worstCurvatureA = Math.Max(worstCurvatureA, Math.Abs(k - 0.5) / 0.5);
                else
                    worstCurvatureB = Math.Max(worstCurvatureB, Math.Abs(k));
            }
        }
        output.WriteLine($"{(curvature ? "Curvature" : "Tangent")}: largest angle to the faces {worstAngle:G3} rad; curvature off the cylinder's {worstCurvatureA:G3} (relative), off the plane's {worstCurvatureB:G3} per mm");
        Assert.True(worstAngle < 1e-6, $"{worstAngle}");
        if (curvature)
        {
            Assert.True(worstCurvatureA < 1e-5, $"{worstCurvatureA}");
            Assert.True(worstCurvatureB < 1e-5, $"{worstCurvatureB}");
        }

        // It runs from edge to edge
        foreach (var edge in new[] { edgeA, edgeB })
            Assert.True(face.DistanceTo(edge.PositionAt(0.5)) < 1e-6);
    }
}
