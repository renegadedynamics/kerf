// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Drawing;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A closed solid's mesh holding less than the solid by more than 5% of its volume warns, <c>mesh.volume-short</c>
/// (decisions 3095 and 3096): the mesher bounds a distance, not a volume, and a deflection taken from the box's diagonal
/// can be coarse for a part's thin features. Ordinary parts at every default deflection don't warn.
/// </summary>
public class MeshVolumeWarningTests
{
    // Sections on a ring of radius 100, each in the plane square to the ring there, its x the ring's axis: the review's
    // (lane RING, decision 3128) ellipses 5 x 0.5 at 0, 90 and 180 degrees, lofted ruled
    internal static Shape RingLoft(double major, double minor, bool ruled, bool solid = true)
    {
        var sections = new List<Shape>();
        foreach (double degrees in new[] { 0.0, 90, 180 })
        {
            double t = degrees * Math.PI / 180;
            var frame = new Frame3D(new Point3D(100 * Math.Cos(t), 100 * Math.Sin(t), 0), new Direction3D(-Math.Sin(t), Math.Cos(t), 0), new Direction3D(0, 0, 1));
            sections.Add(new MakeWire(new MakeEdge(new Ellipse3D(frame, major, minor)).Edge()).Wire());
        }

        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(sections, new LoftOptions { Ruled = ruled, MakeSolid = solid });
        Assert.True(loft.IsSuccess, string.Join("; ", loft.Diagnostics));
        return loft.Value.Shape;
    }

    // The review's deflection: a 1,500th of the box's diagonal (0.15 here), at the kernel's angle
    private static MeshOptions Review(Shape shape) =>
        new() { LinearDeflection = shape.Bounds().Value.Size.Magnitude / 1500, AngularDeflection = Angle.FromRadians(0.5) };

    // Kerf.Modeling's default: a thousandth of the box's diagonal, at 0.2 radians
    private static MeshOptions Modeling(Shape shape) =>
        new() { LinearDeflection = shape.Bounds().Value.Size.Magnitude / 1000, AngularDeflection = Angle.FromRadians(0.2) };

    private static Diagnostic? VolumeShort(Result<ShapeMesh> meshed) =>
        meshed.Diagnostics.SingleOrDefault(d => d.Code == MeshDiagnostics.VolumeShort);

    [Fact]
    public void The_ruled_loft_of_thin_ellipses_warns_with_its_shortfall_and_the_deflection()
    {
        // Every point of its mesh within 0.90 of the deflection (the review's measure), and 7.86% short: a deflection
        // coarse for a section 1.0 thick
        Shape loft = RingLoft(5, 0.5, ruled: true);
        Result<ShapeMesh> meshed = Mesher.Mesh(loft, Review(loft));
        Assert.True(meshed.IsSuccess);
        Diagnostic warning = Assert.IsType<Diagnostic>(VolumeShort(meshed));
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.True(warning.TryGetValue("shortfall", out double shortfall));
        Assert.InRange(shortfall, 0.0780, 0.0792);
        Assert.True(warning.TryGetValue("deflection", out double deflection));
        Assert.Equal(0.15, deflection, 3);
        // Within what a mesh kept to that deflection may lose: the deflection is coarse, the mesh isn't off
        Assert.True(warning.TryGetValue("bound", out double bound));
        Assert.True(bound > shortfall);
        Assert.True(Assert.Single(warning.Shapes.ToArray()).IsSame(new Explorer(loft, ShapeKind.Solid).Current()));
        Assert.StartsWith("The mesh of the solid holds 7.86% less volume than the solid (", warning.Message);
        Assert.Contains("at a deflection of 0.15, which a mesh within that deflection may lose", warning.Message);
        Assert.Contains("Mesh it with a finer deflection, such as 0.048", warning.Message);

        // At Kerf.Modeling's default it is short by more again, and at the finer deflection suggested it doesn't warn
        Assert.NotNull(VolumeShort(Mesher.Mesh(loft, Modeling(loft))));
        Assert.Null(VolumeShort(Mesher.Mesh(loft, new MeshOptions { LinearDeflection = 0.048, AngularDeflection = Angle.FromRadians(0.5) })));
    }

    [Fact]
    public void The_check_reads_the_mesh_and_changes_nothing_of_it()
    {
        Shape loft = RingLoft(5, 0.5, ruled: true);
        ShapeMesh checkedMesh = Mesher.Mesh(loft, Review(loft)).Value;
        Result<ShapeMesh> uncheckedResult = Mesher.MeshUnchecked(loft, Review(loft));
        Assert.Null(VolumeShort(uncheckedResult));
        ShapeMesh plain = uncheckedResult.Value;
        Assert.Equal(plain.NodePositions.ToArray(), checkedMesh.NodePositions.ToArray());
        Assert.Equal(plain.Triangles.ToArray(), checkedMesh.Triangles.ToArray());
    }

    [Fact]
    public void A_mesh_off_its_surface_says_so()
    {
        // The smooth loft of the same ellipses: its mesher's defect (decision 3128, queued for KBUGS) leaves bands of
        // its face spanned by long triangles, 28% short and past what a mesh within its deflection could lose; the mesh
        // also warns mesh.deflection-exceeded
        Shape loft = RingLoft(5, 0.5, ruled: false);
        Result<ShapeMesh> meshed = Mesher.Mesh(loft, MeshOptions.Default);
        Diagnostic warning = Assert.IsType<Diagnostic>(VolumeShort(meshed));
        Assert.Contains(meshed.Diagnostics, d => d.Code == MeshDiagnostics.DeflectionExceeded);
        Assert.True(warning.TryGetValue("shortfall", out double shortfall) && warning.TryGetValue("bound", out double bound) && shortfall > bound);
        Assert.Contains("more than a mesh within that deflection could lose", warning.Message);
        Assert.Contains("so the mesh is off its surface somewhere", warning.Message);
    }

    [Fact]
    public void An_open_shell_isnt_compared()
    {
        // The same ruled loft as a shell: no volume to compare its mesh with
        Shape shell = RingLoft(5, 0.5, ruled: true, solid: false);
        Assert.Null(VolumeShort(Mesher.Mesh(shell, Review(shell))));
    }

    [Fact]
    public void Only_the_short_solid_of_a_compound_is_named()
    {
        Shape box = new MakeBox(new Point3D(0, -300, 0), 10, 10, 10).Shape();
        Shape loft = RingLoft(5, 0.5, ruled: true);
        Shape both = Builder.MakeCompound(box, loft);
        Result<ShapeMesh> meshed = Mesher.Mesh(both, Review(loft));
        Diagnostic warning = Assert.IsType<Diagnostic>(VolumeShort(meshed));
        Assert.True(warning.TryGetValue("solid", out double index));
        Assert.Equal(1, index);
        Assert.StartsWith("The mesh of solid 1 holds 7.86% less volume", warning.Message);
    }

    [Fact]
    public void The_solids_volume_is_read_where_it_is_kept_and_measured_coarsely_unkept_where_it_isnt()
    {
        // A frozen shape's volume, measured once, is kept (decision 3020), and the check reads it, measuring nothing
        Shape loft = RingLoft(5, 0.5, ruled: true);
        Shape solid = new Explorer(loft, ShapeKind.Solid).Current();
        _ = solid.IntegrateVolume().Value;
        Assert.True(KeptVolumes.TryKept(solid, out _));
        int measured = KeptVolumes.s_measured;
        Assert.NotNull(VolumeShort(Mesher.Mesh(loft, Review(loft))));
        Assert.Equal(measured, KeptVolumes.s_measured);

        // One not kept (the smooth loft, whose building measures no volume) is measured coarsely on the side, and nothing
        // is kept: the check costs a coarse measure, not the default's (review 1's F2)
        Shape fresh = RingLoft(5, 0.5, ruled: false);
        Shape freshSolid = new Explorer(fresh, ShapeKind.Solid).Current();
        Assert.False(KeptVolumes.TryKept(freshSolid, out _));
        measured = KeptVolumes.s_measured;
        Diagnostic warning = Assert.IsType<Diagnostic>(VolumeShort(Mesher.Mesh(fresh, MeshOptions.Default)));
        Assert.Equal(measured, KeptVolumes.s_measured);
        Assert.False(KeptVolumes.TryKept(freshSolid, out _));
        // The coarse figure is within 1e-2 of the volume, as its tolerance says (its confirmed doubt is far less)
        Assert.True(warning.TryGetValue("volume", out double coarse));
        double exact = fresh.IntegrateVolume().Value;
        Assert.InRange(Math.Abs(coarse - exact) / exact, 0, 1e-2);

        // The band is the coarse figure's confirmed doubt, not its tolerance: the o-ring at a twentieth of its diagonal,
        // 6.3% short, 1.3% from the line, is decided by its coarse figure (a doubt of about 1e-6), with nothing kept or
        // measured to the default, mesh after mesh
        Shape ring = new MakeTorus(20, 0.5).Shape();
        Shape ringSolid = new Explorer(ring, ShapeKind.Solid).Current();
        var coarseMesh = new MeshOptions { LinearDeflection = ring.Bounds().Value.Size.Magnitude / 20, AngularDeflection = Angle.FromRadians(0.5) };
        measured = KeptVolumes.s_measured;
        Assert.NotNull(VolumeShort(Mesher.Mesh(ring, coarseMesh)));
        Assert.NotNull(VolumeShort(Mesher.Mesh(ring, coarseMesh)));
        Assert.Equal(measured, KeptVolumes.s_measured);
        Assert.False(KeptVolumes.TryKept(ringSolid, out _));

        // A mirrored instance reads its home figure (review 1's F7)
        Shape mirrored = loft.MovedAsPlacement(new Placement(Transform3D.Mirror(new Point3D(0, 0, 0))));
        measured = KeptVolumes.s_measured;
        Assert.NotNull(VolumeShort(Mesher.Mesh(mirrored, Review(loft))));
        Assert.Equal(measured, KeptVolumes.s_measured);
    }

    // The fine path (the re-review): a mesh whose shortfall is within the coarse figure's band of the line, 5e-5 of 95% of
    // the volume either side of it, is judged by the volume measured to the default and kept. A torus of 20 x 2, fresh,
    // nothing kept; its volume 2 pi^2 R r^2 by its closed form, so the test measures nothing itself. Its faces are
    // elementary, their confirmed doubt nought, so the band is the floor's, 2e-4 of the volume, and 4.75e-5 is inside it
    [Theory]
    [InlineData(+1, false)]
    [InlineData(-1, true)]
    public void A_shortfall_within_the_coarse_band_is_judged_by_the_fine_volume_which_is_kept(int side, bool warns)
    {
        Shape torus = new MakeTorus(20, 2).Shape();
        Shape solid = new Explorer(torus, ShapeKind.Solid).Current();
        double volume = 2 * Math.PI * Math.PI * 20 * 2 * 2;
        Assert.False(KeptVolumes.TryKept(solid, out _));
        int measured = KeptVolumes.s_measured;
        var mesh = new MeshVolumes.SolidMesh(0, 0.95 * volume * (1 + side * 5e-5), 1, 0);
        var warnings = MeshVolumes.Warnings(torus, [mesh], 0.1, false, null, default);
        Assert.Equal(measured + 1, KeptVolumes.s_measured);
        Assert.True(KeptVolumes.TryKept(solid, out double kept));
        Assert.Equal(volume, kept, 6);
        Assert.Equal(warns, warnings.Any(d => d.Code == MeshDiagnostics.VolumeShort));
    }

    [Fact]
    public void A_coarse_figure_that_failed_falls_back_to_the_fine_volume()
    {
        // A coarse figure that couldn't be had (a face not confirmed, a fit past its tolerance), as the measure beside the
        // mesher hands it over: the volume is measured to the default and kept, and the verdict taken from it
        Shape torus = new MakeTorus(20, 2).Shape();
        Shape solid = new Explorer(torus, ShapeKind.Solid).Current();
        double volume = 2 * Math.PI * Math.PI * 20 * 2 * 2;
        using var failed = new MeshVolumes.CoarseMeasure(
            Task.FromResult<MeshVolumes.CoarseFigure?[]>([new MeshVolumes.CoarseFigure(double.NaN, double.NaN, true)]), new CancellationTokenSource());
        int measured = KeptVolumes.s_measured;
        var warnings = MeshVolumes.Warnings(torus, [new MeshVolumes.SolidMesh(0, 0.8 * volume, 1, 0)], 0.1, false, null, default, failed);
        Assert.Equal(measured + 1, KeptVolumes.s_measured);
        Assert.True(KeptVolumes.TryKept(solid, out _));
        Diagnostic warning = Assert.Single(warnings);
        Assert.True(warning.TryGetValue("shortfall", out double shortfall));
        Assert.Equal(0.2, shortfall, 6);
    }

    [Fact]
    public void A_fit_reported_in_an_isolated_scope_doesnt_reach_the_scopes_round_it()
    {
        // The volume measured for the check runs in a scope of its own: an approximation its integration kept past its
        // tolerance is that figure's, not the mesh's warning (review 1's F3)
        using InexactFits.Scope outer = InexactFits.Watch();
        using (InexactFits.Scope inner = InexactFits.WatchIsolated())
        {
            InexactFits.Report(0.1, 0.01, "a test curve");
            Assert.Equal(1, inner.Recorded.Count);
        }

        Assert.Equal(0, outer.Recorded.Count);
        InexactFits.Report(0.1, 0.01, "a test curve");
        Assert.Equal(1, outer.Recorded.Count);
    }

    // Review 1's F1: a box of 20 holding a closed shell of a sphere of 8 as an internal shell, the sphere as made and
    // mirrored (copied, so its surface's natural normal points in). An internal shell bounds nothing, and the solid's
    // volume leaves it out; so does the mesh's now. Before, the mirrored one read 26.71% short (a false warning) and the
    // other 27% over, masking any shortfall
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void An_internal_shell_counts_in_neither_volume(bool mirrored)
    {
        Shape box = new MakeBox(20, 20, 20).Shape();
        Shape sphere = new MakeSphere(new Point3D(10, 10, 10), 8).Shape();
        if (mirrored)
        {
            sphere = new Transform(sphere, Transform3D.Mirror(new Point3D(10, 10, 10)), true).Shape();
        }

        Shape outer = new Explorer(box, ShapeKind.Shell).Current();
        Shape inner = new Explorer(sphere, ShapeKind.Shell).Current().Oriented(Orientation.Internal);
        Shape solid = Builder.MakeSolid([outer, inner]);
        Assert.Equal(8000, solid.IntegrateVolume().Value, 6);
        Result<ShapeMesh> meshed = Mesher.Mesh(solid, new MeshOptions { LinearDeflection = 0.02, AngularDeflection = Angle.FromRadians(0.5) });
        Assert.Null(VolumeShort(meshed));

        // A real shortfall isn't masked: the box's mesh read alone, as the check reads it
        Shape target = Kerf.Engine.Meshing.IncrementalMesh.Meshed(solid, new Kerf.Engine.Meshing.Tools.ToolParameters { Deflection = 0.02, Angle = 0.5 });
        MeshVolumes.SolidMesh read = Assert.Single(MeshVolumes.Read(target, 0.02));
        Assert.Equal(8000, Math.Abs(read.Volume), 6);
    }

    [Fact]
    public void Render_checks_as_ToScene_does()
    {
        // Review 1's F4: Render's default deflection is a thousandth of the size, as Kerf.Modeling's is, so a thin part
        // visibly thinned isn't drawn in silence
        Shape loft = RingLoft(5, 0.5, ruled: true);
        Result<Kerf.Drawing.RgbaImage> picture = loft.Render(Kerf.Drawing.Camera.Isometric);
        Assert.True(picture.IsSuccess);
        Assert.Contains(picture.Diagnostics, d => d.Code == MeshDiagnostics.VolumeShort);
    }

    public static TheoryData<string> Parts => ["box", "cylinder", "thin rod", "sphere", "cone", "torus", "o-ring", "filleted box", "thin disc", "tube"];

    private static Shape Part(string name) => name switch
    {
        "box" => new MakeBox(10, 10, 10).Shape(),
        "cylinder" => new ApiMakeCylinder(5, 10).Shape(),
        "thin rod" => new ApiMakeCylinder(0.2, 100).Shape(),
        "sphere" => new MakeSphere(5).Shape(),
        "cone" => new ApiMakeCone(5, 0, 10).Shape(),
        "torus" => new MakeTorus(10, 2).Shape(),
        "o-ring" => new MakeTorus(20, 0.5).Shape(),
        "filleted box" => FilletedBox(),
        "thin disc" => new ApiMakeCylinder(50, 0.5).Shape(),
        _ => Kerf.Booleans.BooleanOperations.Cut([new ApiMakeCylinder(10, 50).Shape()], [new ApiMakeCylinder(9.5, 50).Shape()]).Value.Shape,
    };

    private static Shape FilletedBox()
    {
        Shape box = new MakeBox(10, 10, 10).Shape();
        var fillet = new MakeFillet(box);
        foreach (Shape edge in Kerf.Engine.Meshing.MeshExtraction.Edges(box))
        {
            fillet.Add(2, ShapeCasts.Edge(edge));
        }

        return fillet.Shape();
    }

    [Theory]
    [MemberData(nameof(Parts))]
    public void An_ordinary_part_at_each_default_doesnt_warn(string name)
    {
        // The kernel's and the writers' default (0.001, 0.5 radians), Kerf.Modeling's (0.1% of the diagonal, 0.2 radians)
        // and the review's (a 1,500th, 0.5 radians): the most any is short is 1.1% (a torus at the review's); and a coarse
        // deflection, a twentieth of the diagonal, where the angle governs the mesh: at most 4.4% (the sphere at 0.5)
        Shape part = Part(name);
        double coarse = part.Bounds().Value.Size.Magnitude / 20;
        var sets = new List<MeshOptions> { MeshOptions.Default, Modeling(part), Review(part) };
        if (name is not ("thin rod" or "o-ring"))
        {
            // The rod (radius 0.2) and the o-ring (0.5) are thin against a twentieth of their diagonals (5 and 2.9): a
            // mesh of them so coarse loses 36% and 6.3%, and warns, rightly
            sets.Add(new MeshOptions { LinearDeflection = coarse, AngularDeflection = Angle.FromRadians(0.5) });
            sets.Add(new MeshOptions { LinearDeflection = coarse, AngularDeflection = Angle.FromRadians(0.2) });
        }

        foreach (MeshOptions options in sets)
        {
            Result<ShapeMesh> meshed = Mesher.Mesh(part, options);
            Assert.True(meshed.IsSuccess);
            Assert.Null(VolumeShort(meshed));
            Assert.DoesNotContain(meshed.Diagnostics, d => d.Code == MeshDiagnostics.VolumeMismatch);
        }
    }

    // Decision 88206: off either way by more than half as much again as the area times the deflection. The bound is a hundredth
    // of the volume here, so the limit is 1.5% of it
    [Theory]
    [InlineData(1.02, true)]    // held more, which nothing said
    [InlineData(0.98, true)]    // held less, under the 5% that mesh.volume-short is for
    [InlineData(1.01, false)]
    [InlineData(0.99, false)]
    public void A_mesh_that_holds_what_none_so_near_its_faces_could_warns(double share, bool warns)
    {
        Shape torus = new MakeTorus(20, 2).Shape();
        double volume = 2 * Math.PI * Math.PI * 20 * 2 * 2;
        int measured = KeptVolumes.s_measured;
        var warnings = MeshVolumes.Warnings(torus, [new MeshVolumes.SolidMesh(0, share * volume, 0.1 * volume, 0.01 * volume)], 0.1, false, null, default);
        Assert.Equal(warns, warnings.Any(d => d.Code == MeshDiagnostics.VolumeMismatch));
        // The volume is measured finely only before saying so: a right mesh costs what it did
        Assert.Equal(measured + (warns ? 1 : 0), KeptVolumes.s_measured);
        if (warns)
        {
            Diagnostic said = Assert.Single(warnings);
            Assert.Equal(Severity.Warning, said.Severity);
            Assert.Equal(ShapeKind.Solid, Assert.Single(said.Shapes).Type);
            Assert.True(said.TryGetValue("volume", out double solid) && Math.Abs(solid - volume) < 1e-6 * volume);
            Assert.True(said.TryGetValue("mesh-volume", out double held) && Math.Abs(held - share * volume) < 1e-9 * volume);
            Assert.Contains(share > 1 ? "2% more" : "2% less", said.Message);
        }
    }

    [Theory]
    [InlineData(0.9, 0, MeshDiagnosticsShort)]     // the shortfall says it already
    [InlineData(1.1, 3, "mesh.open")]              // an open mesh holds nothing to compare
    public void A_mismatch_isnt_said_beside_a_warning_that_says_more(double share, int open, string code)
    {
        Shape torus = new MakeTorus(20, 2).Shape();
        double volume = 2 * Math.PI * Math.PI * 20 * 2 * 2;
        var warnings = MeshVolumes.Warnings(torus, [new MeshVolumes.SolidMesh(0, share * volume, 0.1 * volume, 0.01 * volume, open)], 0.1, false, null, default);
        Assert.Equal(code, Assert.Single(warnings).Code.Value);
    }

    private const string MeshDiagnosticsShort = "mesh.volume-short";

    [Fact]
    public void Edges_that_raise_a_faces_deflection_raise_what_its_mesh_may_be_off_by()
    {
        Shape torus = new MakeTorus(20, 2).Shape();
        double volume = 2 * Math.PI * Math.PI * 20 * 2 * 2;
        Assert.Empty(MeshVolumes.Warnings(torus, [new MeshVolumes.SolidMesh(0, 1.02 * volume, 0.1 * volume, 0.001 * volume, 0, 0.02 * volume)], 0.01, false, null, default));
    }
}
