// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A part's hollow doesn't depend on where the part is or how large (decisions 99601 and 99602). OCCT's CHE900 part, its
/// first face open, hollowed by 5 at its own size, was built or refused by the part's place: moved by 0.1 a 6 m copy of it was
/// refused, and from a hundredth to ten thousand times its size 12 of 21 places built (lane OFX's report). The cause was a
/// point of the 2D intersection on a stretch two section edges share, taken for a crossing by the fits' noise; with such
/// points told from crossings, and a failure made again on a copy scaled to between 400 and 800 mm at every size, the wall is built
/// from a ten-thousandth of the size to a hundred thousand times it, at the origin, 0.1 from it and ten sizes away.
/// </summary>
public class OffsetPlacementTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static Shape Che900()
    {
        string path = Path.Combine(typeof(OffsetPlacementTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                       .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "CHE900_hkg60iob.rle");
        return BrepTools.Read(out Shape shape, path) ? shape : throw new InvalidOperationException("OCCT's test data is missing: run tools/get-occt-testdata.ps1");
    }

    // Areas and volumes by Kerf's adaptive measure, to a relative 1e-6. Not OCCT's fixed Gauss points (decision 1879): on the
    // wall made 6e5 from the origin at a hundred times the size those read one torus face 0.6% too large and the volume
    // 3.3e-4 short, as the edge between two round joins is unevenly parametrized there, where the adaptive measure at 1e-3,
    // 1e-6 and 1e-9, a mesh of the face and its edges' measured distances all give the wall made at the origin
    private static double Area(in Shape shape) => shape.IntegrateAreaOrThrow();

    private static double Volume(in Shape shape) => shape.IntegrateVolumeOrThrow();

    // How far, at most, a point of an edge of the wall is from where it must be: on the part's kept faces, or 5 from them
    // (the edges of the faces the offset made, and the rim's inner edges), measured at nine points of every edge by
    // Kerf's proved distance, the distance's own allowance taken off, in units of the part's own size. A face trimmed
    // wrongly has an edge elsewhere. Measured on copies of the part and the wall brought back to the part's own size and
    // place: at a hundred thousand times the size the distance itself misreads a point (5 read as 1.64 to a cylinder
    // face, with no warning, where the same point 1e-7 of the size away reads 5: lane OFX's hand-back)
    internal static double EdgesOff(Solid part, Face opening, Shape wall, double scale, double shift = 0)
    {
        Shape kept = Builder.MakeCompound(BRepOffset_MakeOffsetTests.SubShapes(part, ShapeKind.Face).Where(f => !f.IsSame(opening))).AsShape();
        if (shift != 0)
        {
            Transform3D back = Transform3D.Translation(new Vector3D(-shift, -shift, -shift));
            kept = kept.Transformed(back, copyGeometry: true).Value.Shape;
            wall = wall.Transformed(back, copyGeometry: true).Value.Shape;
        }
        if (scale != 1)
        {
            Transform3D back = Transform3D.Scale(new Point3D(0, 0, 0), 1 / scale);
            kept = kept.Transformed(back, copyGeometry: true).Value.Shape;
            wall = wall.Transformed(back, copyGeometry: true).Value.Shape;
        }
        double most = 0;
        foreach (Shape e in BRepOffset_MakeOffsetTests.SubShapes(wall, ShapeKind.Edge))
        {
            Edge edge = (Edge)e;
            if (Kerf.Engine.Topology.Brep.Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(edge);
            for (int i = 0; i <= 8; i++)
            {
                Point3D p = curve.Value(curve.FirstParameter() + i / 8.0 * (curve.LastParameter() - curve.FirstParameter()));
                Result<DistanceResult> measured = kept.Distance(Vertex.VertexAt(p));
                if (!measured.IsSuccess || !measured.Diagnostics.IsEmpty)
                {
                    return double.PositiveInfinity;
                }
                double d = measured.Value.Value;
                most = Math.Max(most, Math.Min(d, Math.Abs(d - 5)) - measured.Value.Uncertainty);
            }
        }
        return most;
    }

    internal static (Solid Part, Face Opening) Placed(double scale, double shift)
    {
        Shape part = Che900();
        if (scale != 1)
        {
            part = part.Transformed(Transform3D.Scale(new Point3D(0, 0, 0), scale), copyGeometry: true).Value.Shape;
        }
        if (shift != 0)
        {
            part = part.Transformed(Transform3D.Translation(new Vector3D(shift, shift, shift)), copyGeometry: true).Value.Shape;
        }
        return ((Solid)part.AllSolids()[0], ShapeCasts.Face(new Explorer(part, ShapeKind.Face).Current()));
    }

    // Why the result isn't the wall asked for, or null: valid; 20 faces; its volume the 5 mm wall's (2.12816e6 at the part's own
    // size) and between 5 times its inner faces' area and 5 times the kept faces'; all of it inside the part; and every edge
    // of it on the part or 5 from it, measured
    internal static string? NotTheWall(Solid part, Face opening, Shape wall, double scale, double shift = 0)
    {
        if (wall.Type != ShapeKind.Solid || !new Analyzer(wall).IsValid())
        {
            return "not a valid solid";
        }
        int faces = BRepOffset_MakeOffsetTests.SubShapes(wall, ShapeKind.Face).Count;
        if (faces != 20)
        {
            return $"{faces} faces";
        }
        double cube = scale * scale * scale, volume = Volume(wall);
        if (!(Math.Abs(volume - 2.12816e6 * cube) <= 2.12816e6 * cube * 2e-5))
        {
            return string.Create(CultureInfo.InvariantCulture, $"volume {volume / cube:G7} at the part's size");
        }
        double kept = Area(part) - Area(opening), inner = Area(wall) - kept;
        // the rim is part of 'inner' here, so the lower bound is loosened by the rim's most: the opening's area
        if (!(volume <= 5 * scale * kept * (1 + 1e-4)) || !(volume >= 5 * scale * (inner - Area(opening)) * (1 - 1e-4)))
        {
            return "volume outside its bounds";
        }
        double common = Volume(part.Intersect(wall).Value.Shape);
        if (!(Math.Abs(common - volume) <= volume * 1e-4))
        {
            return string.Create(CultureInfo.InvariantCulture, $"only {common / volume:G5} of it inside the part");
        }
        // every edge on the part or 5 from it, to the tolerance asked (5e-5 of the size; the floor of 1e-6 where the part is small)
        double off = EdgesOff(part, opening, wall, scale, shift);
        return off <= Math.Max(1e-6 / scale, 5e-5) ? null : string.Create(CultureInfo.InvariantCulture, $"an edge {off:G3} (at the part's size) from where it must be");
    }

    public static IEnumerable<object[]> Placements()
    {
        foreach (double scale in new[] { 1e-4, 1e-3, 1e-2, 1e-1, 1, 10, 1e2, 1e3, 1e4, 1e5 })
        {
            foreach (int place in new[] { 0, 1, 2 })
            {
                yield return [scale, place];
            }
        }
    }

    // place 0: as the part is; 1: moved by 0.1 along each axis; 2: moved by ten sizes (6000 at its own size) along each
    internal static double Shift(double scale, int place) => place == 0 ? 0 : place == 1 ? 0.1 : 6000 * scale;

    [Theory]
    [MemberData(nameof(Placements))]
    public void The_CHE900_parts_wall_is_built_at_every_size_and_place(double scale, int place)
    {
        (Solid part, Face opening) = Placed(scale, Shift(scale, place));
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Result<ShapeWithHistory<Solid>> wall = part.Hollow([opening], -5 * scale, new OffsetOptions { Tolerance = Math.Max(1e-6, 5e-5 * scale) });
        string outcome = wall.IsSuccess ? NotTheWall(part, opening, wall.Value.Shape, scale, Shift(scale, place)) ?? "WALL" : "refused " + wall.Error!.Code;
        Diagnostic? scaled = wall.Diagnostics.FirstOrDefault(d => d.Code == OffsetDiagnostics.Scaled);
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"OFX placement x{scale:G3} place {place}: {outcome}{(scaled is not null && scaled.TryGetValue("exponent", out double k) ? $" (scaled 2^{k})" : "")} {watch.ElapsedMilliseconds} ms"));
        // the wall, checked: never another result, and here never a refusal
        Assert.True(wall.IsSuccess, string.Join(" | ", wall.Diagnostics.Select(d => $"{d.Code}: {d.Message}")));
        Assert.Equal("WALL", outcome);
    }
}
