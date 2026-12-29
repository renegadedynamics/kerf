// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Exchange.Documents;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Exchange.Framework.Selection;
using Kerf.Engine.Exchange.Step;
using Kerf.Engine.Exchange.Step.Caf;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Tools;

namespace Kerf.Modeling.Tests.Exchange;

/// <summary>
/// Faults found by putting outside STEP files through Kerf (NIST's PMI test models and NASA's Common Research Model, with
/// <see cref="ExternalStepProbe"/>), each reduced to a small shape or file of its own, so no outside file is needed.
/// A test marked Skip is a fault still open; its reason says what is wrong and where.
/// </summary>
public class ExternalStepCorpusTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static string Corpus(string name) => Path.Combine(AppContext.BaseDirectory, "Reference", "Exchange", "Corpus", name);

    private static global::Kerf.Topology.Shape Read(string path) => Importers.ImportStep(path).Value.Shape;

    // The edges of a mesh on its shared points not met exactly once each way: none for a closed mesh
    private static int OpenEdges(global::Kerf.Meshing.ShapeMesh mesh)
    {
        var directed = new Dictionary<(int, int), int>();
        foreach (global::Kerf.Meshing.MeshTriangle t in mesh.ToPointTriangleArray())
        {
            foreach (var e in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
            {
                directed[e] = directed.GetValueOrDefault(e) + 1;
            }
        }
        return directed.Count(kv => kv.Value != 1 || directed.GetValueOrDefault((kv.Key.Item2, kv.Key.Item1)) != 1);
    }

    /// <summary>
    /// A tessellated solid (AP242's TESSELLATED_SOLID, as NIST's FTC-08 "-tg" file has) reads as a solid of faces that carry
    /// triangles and no surface. Its mesh, and so the STL and 3MF written of it, must be closed, or say it isn't: FTC-08's
    /// came out with 3,766 open edges and no word. Its faces have no edges, so the mesher can't share their points.
    /// </summary>
    [Fact(Skip = "Open: a tessellated solid's mesh is open (each face's nodes its own) and nothing says so; Meshing.Mesher / ShapeMesh points")]
    public void ATessellatedSolidMeshesClosedOrSaysSo()
    {
        var solid = Read(Corpus("tessellated.stp")).AllSolids().Single();
        Result<global::Kerf.Meshing.ShapeMesh> mesh = solid.Mesh();
        Assert.True(mesh.IsSuccess);
        Assert.True(OpenEdges(mesh.Value) == 0 || !mesh.Diagnostics.IsEmpty, $"{OpenEdges(mesh.Value)} open edges, no warning");
    }

    /// <summary>
    /// What reads in must write out: FTC-08 "-tg" has a tessellated sheet beside its tessellated solid, and the sheet was
    /// left out of the STEP written of the model (273 faces in, 272 back), with no word.
    /// </summary>
    [Fact(Skip = "Open: a free tessellated shell is left out of the STEP written, silently; DataExchange TopoDSToStep / STEPControl ActorWrite")]
    public void ATessellatedSheetSurvivesTheRoundTrip()
    {
        var shape = Read(Corpus("tessellated.stp"));
        Assert.Equal(5, shape.AllFaces().Length);
        var stream = new MemoryStream();
        Result written = global::Kerf.Exchange.Step.Write(shape, stream);
        stream.Position = 0;
        Result<ModelShape> back = Importers.ImportStep(stream);
        Assert.True(back.AsShapeFaces() == 5 || !written.Diagnostics.IsEmpty || !back.Diagnostics.IsEmpty,
                    $"{back.AsShapeFaces()} faces back of 5, no warning");
    }

    private static string Nist(string name) => Path.Combine(AppContext.BaseDirectory, "Reference", "Nist", name);

    /// <summary>
    /// NIST's CTC-05 (AP203, geometry only; Reference/Nist/README.md), through import, check, measures, boxes, mesh and
    /// a STEP round trip: where Kerf is right today, kept so. Its one solid has planes, cylinders, cones, spheres, tori and
    /// B-splines; a free surface and wireframe come beside it; it is in inches.
    /// </summary>
    [Fact]
    public void NistCtc05ReadsMeasuresBoxesAndMeshes()
    {
        Result<ModelShape> read = Importers.ImportStep(Nist("nist_ctc_05_asme1_rd.stp"));
        Assert.True(read.IsSuccess);
        Assert.Contains("INCH", read.Value.FileUnits);
        // Its units' entities are among those it says it couldn't read (NAMED_UNIT(*)), yet the inch is applied: it is
        // 19 inches tall, 482.6 mm
        Assert.All(read.Diagnostics, d => Assert.Equal("exchange.entity-skipped", d.Code.Value));
        var shape = read.Value.Shape;
        var solid = Assert.Single(shape.AllSolids());
        Assert.Equal(209, shape.AllFaces().Length);
        // Valid by the default check. (The exact check finds 58 edges whose 3D curves and pcurves part by more than their
        // tolerances, as in nearly every file of the corpus: TheDefaultCheckFindsWhatTheExactOneFinds.)
        Assert.True(solid.Validate().IsValid);

        // The volume by adaptive integration and by OCCT's fixed rule agree to 1e-9; the AP242 file of the same part, made
        // by other software, gives 12694917.589, 2.4e-7 from it
        double volume = solid.Measure(Dimension.Volume).Value.Mass;
        Assert.Equal(12694914.586, volume, 12694914.586 * 1e-6);
        Assert.Equal(volume, solid.IntegrateVolume(new MassOptions { Tolerance = 0 }).Value, volume * 1e-8);

        // The optimal box holds every face's points inside its trim, the box being no longer than needed
        BoundingBox box = Kerf.Measurement.MeasureOperations.Bounds(solid, optimal: true).Value;
        Assert.Equal(482.6, box.Maximum.Z - box.Minimum.Z, 1e-6);
        foreach (var face in solid.AllFaces())
        {
            Assert.True(Shortfall(face, Kerf.Measurement.MeasureOperations.Bounds(face, optimal: true).Value) <= 1e-7);
        }

        // Its mesh at Kerf's default tolerance is closed, and its volume within the deflection's share of the exact one
        var mesh = solid.Mesh(new MeshOptions { LinearDeflection = MeshOptions.For(solid).LinearDeflection }).Value;
        Assert.Equal(0, OpenEdges(mesh));
        Point3D[] q = mesh.ToPointArray();
        double meshVolume = mesh.ToPointTriangleArray().Sum(t => q[t.A].ToVector().Dot(q[t.B].ToVector().Cross(q[t.C].ToVector())) / 6);
        Assert.True(Math.Abs(meshVolume - volume) <= solid.Measure(Dimension.Area).Value.Mass * mesh.Options.LinearDeflection);

        // STEP written and read back: the same solid, faces, volume and box
        var stream = new MemoryStream();
        Assert.True(global::Kerf.Exchange.Step.Write(shape, stream).IsSuccess);
        stream.Position = 0;
        var back = Assert.Single(Importers.ImportStep(stream).Value.Shape.AllSolids());
        Assert.Equal(solid.AllFaces().Length, back.AllFaces().Length);
        Assert.Equal(volume, back.Measure(Dimension.Volume).Value.Mass, volume * 1e-6);
        BoundingBox again = Kerf.Measurement.MeasureOperations.Bounds(back, optimal: true).Value;
        Assert.True((again.Minimum - box.Minimum).Magnitude < 1e-6 && (again.Maximum - box.Maximum).Magnitude < 1e-6);
    }

    // A two-part assembly written as three files (the assembly and a file per part), in a folder of its own
    private static string ThreeFiles(string folder)
    {
        var doc = ExchangeDocument.FromTree(new Tree(DocumentProduct.Assembly("pair",
            DocumentProduct.Part(new Box(1, 1, 1).Shape, "a").Placed(new Placement()),
            DocumentProduct.Part(new Sphere(1).Shape, "b").Placed(new Placement()))
            .Placed(new Placement())));
        var writer = new CafWriter();
        Assert.True(writer.Transfer(doc, ModelType.AsIs, ""));
        string main = Path.Combine(folder, "pair.step");
        Assert.Equal(ReturnStatus.RetDone, writer.Write(main));
        return main;
    }

    // The surface of NASA CRM-HL nlgr01.stp's face 1 (a nose landing gear door): a plain B-spline of degrees 5 and 1, 12 by 2
    // poles, knots 0 (6), 72.33 (3), 120.375 (3), 120.867 (6) along u. Read from its STEP file in inches, so in millimetres
    private static BSplineSurface GearDoor()
    {
        Point3D[] poles =
        [
            new Point3D(8437.6392980683995, -868.61805240481999, 2709.1694468776), new Point3D(8434.4383568705998, -800.97413498273988, 2707.8060483598001),
            new Point3D(8439.6100721049988, -868.23297049273992, 2723.6480581031997), new Point3D(8436.360889449199, -800.59825965118, 2721.9411421114),
            new Point3D(8439.8947096865995, -867.82985972161998, 2738.3294154307996), new Point3D(8436.6032310524006, -800.20633430600003, 2736.277245494),
            new Point3D(8438.4636728738005, -867.41696594745997, 2752.8958334658), new Point3D(8435.1368655573988, -799.80642803951991, 2750.5039978887999),
            new Point3D(8433.3696772198, -866.73640824330005, 2776.6180722544), new Point3D(8429.9960348942004, -799.14977566981997, 2773.6776840279999),
            new Point3D(8423.7862648144001, -866.12115264627994, 2799.0235790816), new Point3D(8420.3867819257994, -798.56076102107988, 2795.5735854735999),
            new Point3D(8419.3061369446004, -865.89375623544004, 2807.6113355153998), new Point3D(8415.8998530535991, -798.34394185604003, 2803.9674956097997),
            new Point3D(8414.0950434297993, -865.68797634982002, 2815.9509757575997), new Point3D(8410.6854494616, -798.14882324449991, 2812.1205725979999),
            new Point3D(8408.2798818571991, -865.51437216312002, 2823.831317401), new Point3D(8404.870557738599, -797.98554721595997, 2819.8264753979997),
            new Point3D(8408.2208625949988, -865.51261538735992, 2823.9111652219999), new Point3D(8404.8115415752, -797.98389511868004, 2819.9045559123997),
            new Point3D(8408.1617812551995, -865.51086193391995, 2823.9909657481999), new Point3D(8404.7524637152001, -797.98224630815992, 2819.9825904019999),
            new Point3D(8408.1026378631996, -865.50911181041999, 2824.0707189795999), new Point3D(8404.6933241585994, -797.98060079202003, 2820.0605788159996),
        ];
        return new BSplineSurface(new Grid<Point3D>(poles, 12, 2), [0, 72.330541714000006, 120.375214028, 120.867305406],
                                  [-7.1054273576099996e-15, 67.733820246899995], [6, 3, 3, 6], [2, 2], 5, 1);
    }

    /// <summary>
    /// K-40b's proved core (PR 1) must never be short of its own surface over the range it was asked for. Asked for this
    /// gear door's surface over its face's parameter range, which starts 2.5e-13 below the surface's first v knot (within
    /// the parametric tolerance, so the core takes it), its upper x is 8437.639 (the first pole's), while the surface
    /// reaches 8439.075 there: 1.436 mm short, with every side said tight. Over the surface's own range it is right. Found
    /// on NASA's nlgr01.stp; DPW-4's faces 39 and 53 are short by 0.94 and 2.69 the same way, their ranges
    /// [0, 1] × [-9.4e-16, 1] and [0.035, 1] × [0, 1 + 1.8e-15].
    /// </summary>
    [Fact]
    public void TheProvedCoreHoldsItsSurface()
    {
        BSplineSurface surface = GearDoor();
        // The face's range, as BrepTools.UVBounds gives it from the face's pcurves
        double u1 = 0, u2 = 120.867305406, v1 = -2.570651550290624E-13, v2 = 67.733820246899995;
        ProvedBox box = ProvedBounds.Surface(surface, u1, u2, v1, v2)!;
        double worst = 0;
        const int n = 400;
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                Point3D p = surface.Value(u1 + (u2 - u1) * i / n, v1 + (v2 - v1) * j / n);
                double[] c = [p.X, p.Y, p.Z];
                for (int k = 0; k < 3; k++)
                {
                    worst = Math.Max(worst, Math.Max(box.Outer[k] - c[k], c[k] - box.Outer[3 + k]));
                }
            }
        }
        Assert.True(worst <= 0, $"The proved box is short of the surface by {worst:G4}");
    }

    private static global::Kerf.Topology.Face OneFace(string name) =>
        Importers.ImportBrep(Corpus(name)).Value.Shape.AllFaces().Single();

    /// <summary>
    /// The loose box of a B-spline over a range a hair past its knots. CRM-HL body01.stp's face 6 has its u range from
    /// -2.9e-8, past the surface's first knot (0) by more than the parametric tolerance (1e-9), so the loose box leaves the
    /// pole hull for a sampled grid, and comes out 0.063 short of the face (its optimal box 0.118 short, beyond every
    /// tolerance of the face by 0.104). The same overhang, below the tolerance, leaves the proved core short
    /// (TheProvedCoreHoldsItsSurface): a sibling. Here a degree-3 surface with one pole lifted, so a narrow bump between
    /// knots, over [-2e-8, 1] along u.
    /// </summary>
    [Fact]
    public void TheLooseBoxHoldsASurfaceASliverPastItsKnots()
    {
        const int n = 23;
        var poles = new Point3D[n * 2];
        for (int i = 0; i < n; i++)
        {
            double z = i == 11 ? 10 : 0;
            poles[2 * i] = new Point3D(i, 0, z);
            poles[2 * i + 1] = new Point3D(i, 1, z);
        }
        // Knots spaced unevenly, so no sample grid falls on the bump's top by chance
        double[] knots = [.. Enumerable.Range(0, n - 2).Select(k => Math.Pow(k / (double)(n - 3), 1.37))];
        int[] mults = [.. Enumerable.Range(0, n - 2).Select(k => k == 0 || k == n - 3 ? 4 : 1)];
        var surface = new BSplineSurface(new Grid<Point3D>(poles, n, 2), knots, [0, 1], mults, [2, 2], 3, 1);
        double u1 = -2e-8, u2 = 1, v1 = 0, v2 = 1;
        var box = new Kerf.Engine.Geometry.Bounds.Computation.BSplineSurfaceBounds(surface).Box(u1, u2, v1, v2, 0);
        box.Get(out _, out _, out _, out _, out _, out double zmax);
        double top = Enumerable.Range(0, 20001).Max(k => surface.Value(k / 20000.0, 0.5).Z);
        Assert.True(top <= zmax, $"The loose box's top {zmax:R} is {top - zmax:G4} below the surface's {top:R}");
    }

    /// <summary>
    /// A face of NIST FTC-07 (AP203, a spherical blend): one of its edges says its 3D curve and its curve on the sphere
    /// agree within 1e-7 at the same parameter (its same-parameter flag set, tolerance 1e-7), but they are 0.0039 apart.
    /// The check measuring edges exactly finds it (invalid curve on surface, invalid same-parameter flag); the default
    /// check, which samples, calls the face valid. Across the corpus the two disagree on 16 of NIST's 18 files and most of
    /// the CRM's: the default calls every solid valid, the exact one finds edges flagged same-parameter beyond their
    /// tolerance in each (58 in CTC-05), with "unorientable shape" beside them. Every face whose optimal box fell short of
    /// its own trim is among them.
    /// </summary>
    [Fact(Skip = "Open: the default check misses an edge 0.0039 off its pcurve at tolerance 1e-7 (the exact check finds it); ModelingAlgorithms BRepCheck (sampled curve-on-surface check)")]
    public void TheDefaultCheckFindsWhatTheExactOneFinds()
    {
        var face = OneFace("ftc07-sphere-face.brep");
        ValidationReport exact = face.Validate(new ValidationOptions { Exact = true });
        Assert.False(exact.IsValid);
        Assert.Contains(exact.Problems, p => p.Code.Value == "check.invalid-curve-on-surface");
        ValidationReport sampled = face.Validate();
        Assert.False(sampled.IsValid, "The default check calls the face valid");
    }

    /// <summary>
    /// The same face's optimal box is short of the face as its own trim has it: a point well inside the trim (by the
    /// face classifier, on the sphere) lies 0.0013 past the box's upper y, where the face's tolerances are all 1e-7. The
    /// box is built from the edges' 3D curves, the trim from their pcurves, and the two disagree (the test above). Either
    /// the face is refused as invalid or the box holds it: a box short by 13,000 times the tolerance, silently, is neither.
    /// </summary>
    /// <remarks>
    /// Closed by decision 2747: where AdjustFaceBox cuts a side back to the edges, it reads each edge's pcurve on the
    /// sphere as well as its 3D curve.
    /// </remarks>
    [Fact]
    public void TheOptimalBoxHoldsTheSphereFaceItsTrimMakes()
    {
        var face = OneFace("ftc07-sphere-face.brep");
        BoundingBox box = Kerf.Measurement.MeasureOperations.Bounds(face, optimal: true).Value;
        Assert.True(Shortfall(face, box) <= 1e-7, $"Short of the face's trim by {Shortfall(face, box):G4}");
    }

    // How far the face's points inside its trim lie outside a box: the surface along each pcurve (4,001 points over its own
    // range, past the surface's knots where it goes there) and over a 201 × 201 grid of the parameters its pcurves reach,
    // the face classifier's In
    private static double Shortfall(global::Kerf.Topology.Face face, BoundingBox box)
    {
        var adaptor = new FaceSurfaceAdaptor(face);
        var classifier = new FClass2d(face, 1e-9);
        BrepTools.ReachedUVBounds(face, out double u1, out double u2, out double v1, out double v2);
        double worst = 0;
        foreach (global::Kerf.Topology.Edge edge in face.AllEdges())
        {
            Curve2D? pcurve = global::Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(edge, face, out double f, out double l);
            for (int k = 0; pcurve is not null && k <= 4000; k++)
            {
                Point2D q = pcurve.Value(f + (l - f) * k / 4000);
                Point3D p = adaptor.EvalD0(q.X, q.Y);
                worst = Math.Max(worst, Math.Max(Math.Max(Math.Max(box.Minimum.X - p.X, p.X - box.Maximum.X), Math.Max(box.Minimum.Y - p.Y, p.Y - box.Maximum.Y)),
                                                 Math.Max(box.Minimum.Z - p.Z, p.Z - box.Maximum.Z)));
            }
        }
        const int n = 200;
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                double u = u1 + (u2 - u1) * i / n, v = v1 + (v2 - v1) * j / n;
                if (classifier.Perform(new Point2D(u, v)) != Containment.In)
                {
                    continue;
                }
                Point3D p = adaptor.EvalD0(u, v);
                worst = Math.Max(worst, Math.Max(Math.Max(Math.Max(box.Minimum.X - p.X, p.X - box.Maximum.X), Math.Max(box.Minimum.Y - p.Y, p.Y - box.Maximum.Y)),
                                                 Math.Max(box.Minimum.Z - p.Z, p.Z - box.Maximum.Z)));
            }
        }
        return worst;
    }

    /// <summary>
    /// A face of NIST CTC-02 (AP203 with PMI): a B-spline trimmed and periodic one way, whose area couldn't be confirmed
    /// (and so neither could CTC-02's volume, in both its AP203 files; its AP242 file measures). Kerf is right to say so
    /// rather than give a number it can't stand by; this keeps it that way: the area is either confirmed and agrees with a
    /// fine mesh's, or refused with measurement.accuracy-unconfirmed, never a quiet number. (Its edge is 0.0104 off its pcurve at
    /// tolerance 0.00776, which the exact check finds.)
    /// </summary>
    [Fact]
    public void AnAreaIsConfirmedOrRefusedNeverQuiet()
    {
        var face = OneFace("ctc02-trimmed-bspline-face.brep");
        Result<MassProperties> area = face.Measure(Dimension.Area);
        if (area.IsSuccess)
        {
            var mesh = face.Mesh(new MeshOptions { LinearDeflection = 1e-3 }).Value;
            double meshed = mesh.ToPointTriangleArray().Sum(t =>
            {
                Point3D[] q = mesh.ToPointArray();
                return 0.5 * (q[t.B] - q[t.A]).Cross(q[t.C] - q[t.A]).Magnitude;
            });
            Assert.True(Math.Abs(area.Value.Mass - meshed) <= 1e-3 * meshed, $"area {area.Value.Mass} against the mesh's {meshed}");
        }
        else
        {
            Assert.Equal("measurement.accuracy-unconfirmed", area.Error!.Code.Value);
        }
    }

    /// <summary>
    /// NIST CTC-02 (AP203 with PMI), face 368 of its <c>Faces()</c> (Swarf's request 65): a B-spline face whose edges'
    /// 3D curves part from their pcurves by up to 3e-5, at tolerances of 7.4e-3 to 1e-2, and whose one pcurve dips past the
    /// surface's knot at v = 0 to −1.4e-4. AdjustFaceBox cut the optimal box's upper y back to its edges' 3D curves,
    /// 330.6087149, where the surface along edge 2's pcurve (at v = 3.3e-4, inside the knots) reaches 330.6087382: 2.3e-5
    /// short of the face (decision 2747). Written from the file by <see cref="ExternalStepProbe.Extract"/>.
    /// </summary>
    [Fact]
    public void TheOptimalBoxHoldsTheFaceItsPcurvesTrim()
    {
        var face = OneFace("ctc02-ap203-face368.brep");
        BoundingBox box = Kerf.Measurement.MeasureOperations.Bounds(face, optimal: true).Value;
        Assert.True(box.Maximum.Y >= 330.6087382, $"The box's upper y {box.Maximum.Y:R} is short of the face's 330.6087382");
        Assert.True(Shortfall(face, box) <= 1e-9, $"Short of the face's trim by {Shortfall(face, box):G4}");
    }

    /// <summary>
    /// The same face's area and volume: the pcurve that dips past the surface's knot is why it is integrated along, as before kernel
    /// decision 89216. Across, its area came to 10487.936 and was said to be within 4e-10 of itself. The figure is another
    /// integration's, by 24 Gauss points on every piece of the boundary between the knots of either.
    /// </summary>
    [Theory]
    [InlineData(1e-6)]
    [InlineData(1e-9)]
    public void AFaceTrimmedPastItsSurfaceKeepsItsArea(double tolerance)
    {
        double area = OneFace("ctc02-ap203-face368.brep").MassProperties(Dimension.Area, new MassOptions { Tolerance = tolerance }).Mass;
        Assert.InRange(Math.Abs(area / 10488.170916098159 - 1), 0, 2e-9);
    }

    // NIST CTC-02 (AP203 with PMI) where it is on this machine: KERF_NIST_PMI_DIR, the folder of NIST's PMI STEP files
    private static readonly string NistCtc02Path = Path.Combine(Environment.GetEnvironmentVariable("KERF_NIST_PMI_DIR") ?? "",
                                                                "AP203 with PMI", "nist_ctc_02_asme1_ap203.stp");

    /// <summary>A fact skipped, and saying why, where NIST CTC-02 isn't on this machine.</summary>
    private sealed class NistCtc02FactAttribute : FactAttribute
    {
        public NistCtc02FactAttribute()
        {
            if (string.IsNullOrEmpty(Environment.GetEnvironmentVariable("KERF_NIST_PMI_DIR")) || !File.Exists(NistCtc02Path))
            {
                Skip = $"NIST CTC-02 isn't here ({NistCtc02Path}); set KERF_NIST_PMI_DIR to the folder of NIST's PMI STEP files";
            }
        }
    }

    /// <summary>
    /// The whole of NIST CTC-02 (AP203 with PMI), where it is on this machine (<c>KERF_NIST_PMI_DIR</c>, the folder of NIST's
    /// PMI STEP files, holding <c>AP203 with PMI</c>; skipped where it isn't): faces 368 and 369 of <c>Faces()</c>, the two
    /// Swarf's request 65 names, through <c>Bounds(optimal: true)</c>, each against its trim.
    /// </summary>
    [NistCtc02Fact]
    public void NistCtc02FacesOptimalBoxesHoldTheirTrims()
    {
        ShapeList<Face> faces = Importers.ImportStep(NistCtc02Path).Value.Faces();
        foreach (int i in new[] { 368, 369 })
        {
            BoundingBox box = faces[i].Bounds(optimal: true).Value;
            double shortBy = Shortfall(faces[i].AsShape().AllFaces().Single(), box);
            output.WriteLine($"Face {i}: optimal box short of its trim by {shortBy:G4}");
            Assert.True(shortBy <= 1e-9, $"Face {i}'s optimal box is short of its trim by {shortBy:G4}");
        }
    }

    /// <summary>
    /// The skipped-entity warning ended "Nothing else was read: the model is empty" when no vertex was read; NIST's FTC-08
    /// "-tg" file read 273 tessellated faces (which have no vertices) and was told it was empty. A model is empty where it
    /// holds no face, edge or vertex (the kernel's decision 3001), and an empty one is now a failure.
    /// </summary>
    [Fact]
    public void ATessellatedModelIsNotCalledEmpty()
    {
        Result<ModelShape> read = Importers.ImportStep(Corpus("tessellated-skipped.stp"));
        Assert.True(read.IsSuccess);
        Assert.Equal(5, read.Value.Shape.AllFaces().Length);
        Diagnostic skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped");
        Assert.DoesNotContain("the model is empty", skipped.Message);
    }

    /// <summary>
    /// Points read in must be written out. NIST's CTC and FTC files carry wireframe beside the solid (a geometric curve set
    /// with points); STEP written of what was read loses the points (CTC-01: 433 vertices in, 411 back) and splits the
    /// curve set's compound into one compound per edge, with no word. A compound of a line and a point beside a box shows it;
    /// a point alone beside the box survives.
    /// </summary>
    [Fact(Skip = "Open: a point in a compound beside a curve (as CTC-01's wireframe) is left out of the STEP written, silently (a point alone beside the solid survives); DataExchange TopoDSToStep / STEPControl ActorWrite")]
    public void AFreeVertexSurvivesTheRoundTrip()
    {
        // As CTC-01's wireframe: a compound of a curve and a point beside the solid
        var wireframe = Compound.Create([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 20), new Point3D(10, 0, 20)).Value.AsShape(),
                                                             global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(20, 0, 0)).AsShape()]);
        var compound = Compound.Create([new Box(10, 10, 10).Shape, wireframe.AsShape()]);
        var stream = new MemoryStream();
        Result written = global::Kerf.Exchange.Step.Write(compound.AsShape(), stream);
        Assert.True(written.IsSuccess);
        stream.Position = 0;
        Result<ModelShape> back = Importers.ImportStep(stream);
        Assert.True(back.IsSuccess);
        int vertices = back.Value.Shape.AllVertices().Length;
        Assert.True(vertices == 11 || !written.Diagnostics.IsEmpty, $"{vertices} vertices back of 11, no warning");
    }

    /// <summary>
    /// NASA's CRM-HL parts name the CAD file they came from as a document of their product definition (a
    /// PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS with a description of $, which can't be read). Read from its path the
    /// file reads, saying the definition was skipped; read from a stream (as an application that opens a file it was
    /// handed does) the whole file is refused as "refers to 1 other STEP file(s)". The same data should read the same way.
    /// </summary>
    [Fact(Skip = "Open: a document reference that the path read skips makes the stream read refuse the whole file; DataExchange Exchange/Step.cs ReadCore (ExternRefs counted before transfer)")]
    public void ADocumentReferenceDoesNotRefuseAStream()
    {
        string path = Corpus("document-reference.stp");
        Result<ModelShape> fromPath = Importers.ImportStep(path);
        Assert.True(fromPath.IsSuccess);
        Assert.Single(fromPath.Value.Shape.AllSolids());
        using var stream = File.OpenRead(path);
        Result<ModelShape> fromStream = Importers.ImportStep(stream);
        Assert.True(fromStream.IsSuccess, fromStream.Error?.ToString());
        Assert.Single(fromStream.Value.Shape.AllSolids());
    }

    /// <summary>
    /// An assembly whose part file is missing beside it must say so. Found on NASA's CRM-HL parts, each of which names a
    /// document it was made from as an external reference: the import read it as nothing and said nothing of it.
    /// </summary>
    [Fact]
    public void AMissingExternalFileIsSaid()
    {
        string folder = Path.Combine(Path.GetTempPath(), $"kerf-extern-{Guid.NewGuid():N}");
        Directory.CreateDirectory(folder);
        try
        {
            string main = ThreeFiles(folder);
            string[] parts = [.. Directory.GetFiles(folder).Where(f => f != main)];
            Assert.Equal(2, parts.Length);
            File.Delete(parts[0]);

            Result<ModelShape> read = Importers.ImportStep(main);
            // One part is gone: a model with one part and no word of the other is a quiet wrong
            Assert.True(!read.IsSuccess || !read.Diagnostics.IsEmpty,
                        $"Read {(read.IsSuccess ? read.Value.GetType().Name : "nothing")} with no warning of the missing file");
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }
}

internal static class CorpusResults
{
    // The faces of a model read, or -1 where it didn't read
    public static int AsShapeFaces(this Result<ModelShape> read) => read.IsSuccess ? read.Value.Shape.AllFaces().Length : -1;
}
