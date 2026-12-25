// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A small part's offset that failed or came out not valid is made again on a copy scaled up by 2^k and scaled back
/// (decision 3631). OCCT's CHE900 part scaled by 1e-3 (0.665 across), hollowed by 5e-3 with its first face open, came out a
/// solid that isn't valid (0.0107 where the wall is 0.00213); scaled by 2^10 (2^8 before decision 3554) it is the wall. A box scaled by 1e-4 failed
/// outright. The part is never scaled at 10 or more across, and never where the first run succeeds.
/// </summary>
public class OffsetScaledRetryTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static readonly Point3D Origin = new(0, 0, 0);

    private static Shape Che900()
    {
        string path = Path.Combine(typeof(OffsetScaledRetryTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                       .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "CHE900_hkg60iob.rle");
        return BrepTools.Read(out Shape shape, path) ? shape : throw new InvalidOperationException("OCCT's test data is missing: run tools/get-occt-testdata.ps1");
    }

    private static Shape Scaled(Shape s, double factor) =>
        factor == 1 ? s : s.Transformed(Transform3D.Scale(Origin, factor), copyGeometry: true).Value.Shape;

    private static double Volume(Shape s) => BRepOffset_MakeOffsetTests.Volume(s);

    // The part scaled, and its opening: CHE900's first face (Draw's s_1), a box's top
    private static (Solid Part, Face Opening) Che(double scale)
    {
        Shape part = Scaled(Che900(), scale);
        return ((Solid)part.AllSolids()[0], ShapeCasts.Face(new Explorer(part, ShapeKind.Face).Current()));
    }

    // A box 10 × 10 × 10, its four upright edges rounded by r (none for 0), scaled
    private static (Solid Part, Face Opening) Box(double scale, double r = 0)
    {
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        if (r > 0)
        {
            Edge[] upright = [.. box.AllEdges().Where(e => e.BoundsOrThrow(optimal: true) is var b && b.Maximum.Z - b.Minimum.Z > 5)];
            box = box.Fillet(upright, r).Value.Shape;
        }
        Shape part = Scaled(box, scale);
        return ((Solid)part.AllSolids()[0], part.AllFaces().MaxBy(f => f.BoundsOrThrow(optimal: true).Minimum.Z));
    }

    private static Diagnostic? Note<T>(Result<T> r) => r.Diagnostics.SingleOrDefault(d => d.Code == OffsetDiagnostics.Scaled);

    private string Said<T>(Result<T> r) => string.Join(" | ", r.Diagnostics.Select(d => $"{d.Severity} {d.Code}: {d.Message}"));

    // The wall the scaled run made, scaled back: valid, the copy's volume times 2^-3k, inside the part (its common with the
    // part is itself) and, for CHE900, the 5 mm wall's 2.12816e6 at its scale
    private void AssertTheWall(Solid part, Face opening, Shape wall, double expected, double thickness, double tolerance, int k)
    {
        Assert.True(new Analyzer(wall).IsValid());
        double volume = Volume(wall);
        Assert.Equal(expected, volume, expected * 1e-5);
        // The scaled run made independently: the same copy (the same transformation of the same part), the same run
        double factor = Math.ScaleB(1.0, k);
        Shape copy = Scaled(part, factor);
        Face copyOpening = copy.AllFaces()[Array.FindIndex(part.AllFaces().ToArray(), f => f.IsSame(opening))];
        var there = ((Solid)copy.AllSolids()[0]).Hollow([copyOpening], thickness * factor, new OffsetOptions { Tolerance = tolerance * factor });
        Assert.True(there.IsSuccess, Said(there));
        double scaledBack = Volume(there.Value.Shape) * Math.ScaleB(1.0, -3 * k);
        Assert.Equal(scaledBack, volume, Math.Abs(scaledBack) * 1e-12);
        double common = Volume(part.Intersect(wall).Value.Shape);
        Assert.Equal(volume, common, volume * 1e-4);
    }

    // The owner's case: CHE900 by 1e-3, at the public API's 1e-4 and at the offset rule's floor 1e-6 (Kerf.Modeling's
    // default there), checked and not
    [Theory]
    [InlineData(1e-4, true)]
    [InlineData(1e-6, true)]
    [InlineData(1e-4, false)]
    [InlineData(1e-6, false)]
    public void CHE900_by_a_thousandth_is_the_wall(double tolerance, bool check)
    {
        (Solid part, Face opening) = Che(1e-3);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var wall = part.Hollow([opening], -5e-3, new OffsetOptions { Tolerance = tolerance, CheckResult = check });
        output.WriteLine($"SHO CHE900 x1e-3 tol {tolerance} check {check}: {sw.ElapsedMilliseconds} ms; {Said(wall)}");
        Assert.True(wall.IsSuccess, Said(wall));
        Diagnostic note = wall.Diagnostics[0];
        Assert.Equal(OffsetDiagnostics.Scaled, note.Code);
        Assert.Equal(Severity.Info, note.Severity);
        Assert.True(note.TryGetValue("exponent", out double k));
        Assert.Equal(10, k); // 0.665 across: 2^10 brings it to 681 (decision 3554: 400 to 800)
        Assert.True(note.TryGetValue("factor", out double factor));
        Assert.Equal(1024, factor);
        Assert.DoesNotContain(wall.Diagnostics, d => d.IsError);
        AssertTheWall(part, opening, wall.Value.Shape, 2.12816e6 * 1e-9, -5e-3, tolerance, 10);
        // 20 faces, as at the part's own size (decision 3552)
        Assert.Equal(20, wall.Value.Shape.AllFaces().Length);
    }

    // The history runs from the caller's part: a kept face is modified into a face of the wall, the opening removed
    [Fact]
    public void The_scaled_walls_history_is_the_callers_parts()
    {
        (Solid part, Face opening) = Che(1e-3);
        var wall = part.Hollow([opening], -5e-3);
        Assert.True(wall.IsSuccess, Said(wall));
        var faces = wall.Value.Shape.AllFaces();
        foreach (Face kept in part.AllFaces().Where(f => !f.IsSame(opening)))
        {
            IReadOnlyList<Shape> images = wall.Value.History.Modified(kept);
            Assert.NotEmpty(images);
            Assert.All(images, i => Assert.Contains(faces, f => f.IsSame(i)));
        }
    }

    // A box by 1e-4 (1.7e-3 across) failed at 1e-6; scaled by 2^16 it is the box's wall, 424 × 1e-12. At 1e-3 the first run
    // builds it, and the retry never runs
    [Theory]
    [InlineData(1e-4, 0.0, 424.0, true)]
    [InlineData(1e-3, 0.0, 424.0, false)]
    [InlineData(1e-4, 2.0, 0, true)]
    [InlineData(1e-3, 2.0, 0, null)]
    public void A_small_box_is_its_wall(double scale, double r, double atOne, bool? retried)
    {
        // A box with its upright edges rounded by 2, its top open, hollowed by 1: 10 (84 + 4π) less 9 (60 + π), 300 + 31π
        double expected = (r == 0 ? atOne : 300 + 31 * Math.PI) * scale * scale * scale;
        (Solid part, Face opening) = Box(scale, r);
        int runs = 0;
        Result<ShapeWithHistory<Solid>> wall;
        using (OffsetOperations.Scaled.OnRetry(_ => runs++))
        {
            wall = part.Hollow([opening], -scale, new OffsetOptions { Tolerance = 1e-6 });
        }
        output.WriteLine($"SHO box x{scale} r {r}: retries {runs}; {Said(wall)}");
        Assert.True(wall.IsSuccess, Said(wall));
        Assert.True(new Analyzer(wall.Value.Shape).IsValid());
        Assert.Equal(expected, Volume(wall.Value.Shape), expected * 1e-6);
        Assert.Equal(Volume(wall.Value.Shape), Volume(part.Intersect(wall.Value.Shape).Value.Shape), expected * 1e-4);
        if (retried is { } was)
        {
            Assert.Equal(was ? 1 : 0, runs);
            Assert.Equal(was, Note(wall) is not null);
        }
    }

    // At 10 across or more a failure is retried too (decision 3554), once, checked; unchecked it never is (the result is the
    // engine's, as asked), and never where the first run succeeds. A box with every edge rounded by 2, walled by 1
    // outside (inside it is made, decision 75003), comes out shut at its own size and on its copy, and CHE900's offset outwards
    // isn't valid on either: refused as before, the note after the failure
    [Theory]
    [InlineData(1.0, 1.0)]
    [InlineData(1.0, 0.1)]
    [InlineData(0.6, 0.1)]
    public void At_ten_across_or_more_a_failure_is_retried_once_and_only_checked(double scale, double cheScale)
    {
        // The box 17.3 across, or 10.4; CHE900 665, or 66.5
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Solid rounded = (Solid)Scaled(box.Fillet(box.AllEdges(), 2).Value.Shape, scale).AllSolids()[0];
        Face top = rounded.AllFaces().MaxBy(f => f.BoundsOrThrow(optimal: true).Minimum.Z);
        Shape whole = Scaled(Che900(), cheScale);
        (Solid che, Face opening) = Che(cheScale);
        int runs = 0;
        using (OffsetOperations.Scaled.OnRetry(_ => runs++))
        {
            var hollow = rounded.Hollow([top], scale);
            output.WriteLine($"OFX ten across: hollow {Said(hollow)}");
            Assert.False(hollow.IsSuccess);
            Assert.Equal(1, runs);
            Assert.Equal(OffsetDiagnostics.Scaled, hollow.Diagnostics[^1].Code);
            Assert.Contains("failed too", hollow.Diagnostics[^1].Message, StringComparison.Ordinal);
            var unchecked_ = rounded.Hollow([top], scale, new OffsetOptions { CheckResult = false });
            Assert.Null(Note(unchecked_));
            Assert.Equal(1, runs);
            var offset = whole.Offset(5 * cheScale);
            output.WriteLine($"OFX ten across: offset {Said(offset)}");
            Assert.False(offset.IsSuccess);
            Assert.Equal(cheScale == 1.0 ? 1 : 2, runs); // CHE900 at its own size is 400 to 800 across already: no copy to make
            Assert.True(che.Hollow([opening], -5 * cheScale).IsSuccess);
        }
        Assert.Equal(cheScale == 1.0 ? 1 : 2, runs);
    }

    // CHE900 by 1e-2 and 1e-4 failed at its own size and on decision 3631's copy (2^4 and 2^11: the copy gave its input back
    // at every pipe fit); with decision 3553 and the copy 400 to 800 across (2^6 and 2^13) both are the wall at the offset
    // rule's tolerance. At 1e-4, a fifth of the smaller one's wall, the smaller is still refused, the first failure first
    [Theory]
    [InlineData(1e-2, 6, 1e-6, true)]
    [InlineData(1e-2, 6, 1e-4, true)]
    [InlineData(1e-4, 13, 1e-6, true)]
    [InlineData(1e-4, 13, 1e-4, false)]
    public void A_part_that_failed_scaled_too_is_the_wall_now(double scale, int k, double tolerance, bool built)
    {
        (Solid part, Face opening) = Che(scale);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var wall = part.Hollow([opening], -5 * scale, new OffsetOptions { Tolerance = tolerance });
        output.WriteLine($"SHO CHE900 x{scale} tol {tolerance}: {sw.ElapsedMilliseconds} ms; {Said(wall)}");
        Assert.Equal(built, wall.IsSuccess);
        Diagnostic note = Note(wall)!;
        Assert.Equal(Severity.Info, note.Severity);
        Assert.True(note.TryGetValue("exponent", out double exponent));
        Assert.Equal(k, exponent);
        if (built)
        {
            Assert.Null(OffsetPlacementTests.NotTheWall(part, opening, wall.Value.Shape, scale));
        }
        else
        {
            Assert.True(wall.Diagnostics[0].IsError);
            Assert.Contains("failed too", note.Message, StringComparison.Ordinal);
            // Unchecked the same: nothing made, said so
            var unchecked_ = part.Hollow([opening], -5 * scale, new OffsetOptions { Tolerance = tolerance, CheckResult = false });
            Assert.False(unchecked_.IsSuccess);
            Assert.Equal(OffsetDiagnostics.Scaled, unchecked_.Diagnostics[^1].Code);
        }
    }

    // Far from the origin (the review's probe): the box 1.7e-3 across moved by d on each axis is scaled about the origin, so
    // its copy is d 2^16 out; the wall is valid, in the part, and its volume within the tolerance asked times its area
    // (1e-6 × 5e-6, about 1e-11, against 4.24e-10). Measured: 7e-14 relative at 1, 6e-9 at 1e4
    [Theory]
    [InlineData(0.0)]
    [InlineData(1.0)]
    [InlineData(10.0)]
    [InlineData(100.0)]
    [InlineData(1000.0)]
    [InlineData(10000.0)]
    public void A_small_box_far_from_the_origin_is_its_wall(double by)
    {
        Shape box = Scaled(Solid.Box(10, 10, 10).Value.Shape, 1e-4);
        if (by != 0)
        {
            box = box.Transformed(Transform3D.Translation(new Vector3D(by, by, by)), copyGeometry: true).Value.Shape;
        }
        Solid part = (Solid)box.AllSolids()[0];
        Face top = part.AllFaces().MaxBy(f => f.BoundsOrThrow(optimal: true).Minimum.Z);
        foreach (bool check in new[] { true, false })
        {
            int runs = 0;
            Result<ShapeWithHistory<Solid>> wall;
            using (OffsetOperations.Scaled.OnRetry(_ => runs++))
            {
                wall = part.Hollow([top], -1e-4, new OffsetOptions { Tolerance = 1e-6, CheckResult = check });
            }
            Assert.True(wall.IsSuccess, Said(wall));
            Assert.Equal(1, runs);
            Shape made = wall.Value.Shape;
            Assert.True(new Analyzer(made).IsValid());
            double volume = Volume(made);
            // within the tolerance over the wall's faces' area (about 5e-6 at this size)
            double area = 0;
            foreach (Face f in made.AllFaces())
            {
                var properties = new global::Kerf.Engine.Measurement.Properties();
                global::Kerf.Engine.Measurement.MassPropertiesBuilder.SurfaceProperties(f, properties);
                area += properties.Mass();
            }
            Assert.InRange(Math.Abs(volume - 424e-12), 0, 1e-6 * area);
            Assert.Equal(volume, Volume(part.Intersect(made).Value.Shape), 1e-6 * area);
            output.WriteLine(FormattableString.Invariant($"SHO far box by {by} check {check}: relative error {(volume - 424e-12) / 424e-12:G3}"));
        }
    }

    // Unchecked, faces that meet aren't retried either
    [Fact]
    public void Faces_that_meet_are_not_retried_unchecked()
    {
        (Solid part, Face opening) = Box(1e-3);
        int runs = 0;
        Result<ShapeWithHistory<Solid>> wall;
        using (OffsetOperations.Scaled.OnRetry(_ => runs++))
        {
            wall = part.Hollow([opening], -6e-3, new OffsetOptions { Tolerance = 1e-6, CheckResult = false });
        }
        output.WriteLine($"SHO box x1e-3 by 6e-3 unchecked: retries {runs}; {Said(wall)}");
        Assert.Equal(0, runs);
        Assert.Null(Note(wall));
    }

    // A refusal of principle isn't retried: a small box's wall as thick as half its width
    [Fact]
    public void Faces_that_meet_are_not_retried()
    {
        (Solid part, Face opening) = Box(1e-3);
        int runs = 0;
        Result<ShapeWithHistory<Solid>> wall;
        using (OffsetOperations.Scaled.OnRetry(_ => runs++))
        {
            wall = part.Hollow([opening], -6e-3, new OffsetOptions { Tolerance = 1e-6 });
        }
        output.WriteLine($"SHO box x1e-3 by 6e-3: retries {runs}; {Said(wall)}");
        Assert.False(wall.IsSuccess);
        Assert.Equal(OffsetDiagnostics.FacesMeet, wall.Error!.Code);
        Assert.Equal(0, runs);
        Assert.Null(Note(wall));
    }

    // Cancelled as the retry starts: the operation is cancelled, as any is, and nothing scaled is handed on
    [Fact]
    public void Cancellation_during_the_retry_cancels()
    {
        (Solid part, Face opening) = Box(1e-4);
        using var source = new CancellationTokenSource();
        int runs = 0;
        using (OffsetOperations.Scaled.OnRetry(_ =>
               {
                   runs++;
                   source.Cancel();
               }))
        {
            Assert.ThrowsAny<OperationCanceledException>(() =>
                part.Hollow([opening], -1e-4, new OffsetOptions { Tolerance = 1e-6 }, cancellationToken: source.Token));
        }
        Assert.Equal(1, runs);
    }

    // The same result, bit for bit, each time and on several threads at once
    [Fact]
    public void The_retry_is_deterministic()
    {
        (Solid part, Face opening) = Che(1e-3);
        (Solid box, Face top) = Box(1e-4);
        string Signature(Shape s) =>
            FormattableString.Invariant($"{BitConverter.DoubleToInt64Bits(Volume(s))} {s.AllFaces().Length} {s.AllEdges().Length} {s.AllVertices().Length} ")
            + string.Join(",", s.AllVertices().Select(v => FormattableString.Invariant($"{v.Point.X:R}/{v.Point.Y:R}/{v.Point.Z:R}")));
        string first = Signature(part.Hollow([opening], -5e-3).Value.Shape) + Signature(box.Hollow([top], -1e-4, new OffsetOptions { Tolerance = 1e-6 }).Value.Shape);
        string[] again = new string[4];
        Parallel.For(0, again.Length, i =>
            again[i] = Signature(part.Hollow([opening], -5e-3).Value.Shape) + Signature(box.Hollow([top], -1e-4, new OffsetOptions { Tolerance = 1e-6 }).Value.Shape));
        Assert.All(again, a => Assert.Equal(first, a));
    }

    // The exponent: the least power of two that brings the diagonal to 400 or more; unchecked (not at any size), none at 10
    // or more; at any size (decision 3554), of either sign, none only for a part already 400 to 800 across
    [Theory]
    [InlineData(9.99, 6, 6)]
    [InlineData(6.25, 6, 6)]
    [InlineData(6.26, 6, 6)]
    [InlineData(1, 9, 9)]
    [InlineData(1e-3, 19, 19)]
    [InlineData(10, null, 6)]
    [InlineData(100, null, 2)]
    [InlineData(400, null, null)]
    [InlineData(799, null, null)]
    [InlineData(801, null, -1)]
    [InlineData(6.6e7, null, -17)]
    public void The_exponent_brings_the_part_to_400_or_more(double diagonal, int? k, int? atAnySize)
    {
        double side = diagonal / Math.Sqrt(3);
        Shape cube = Solid.Box(side, side, side).Value.Shape;
        Assert.Equal(k, OffsetOperations.Scaled.Exponent(cube));
        Assert.Equal(atAnySize, OffsetOperations.Scaled.Exponent(cube, anySize: true));
        if (atAnySize is { } e)
        {
            Assert.InRange(diagonal * Math.ScaleB(1.0, e), 400 * (1 - 1e-9), 800);
        }
    }
}
