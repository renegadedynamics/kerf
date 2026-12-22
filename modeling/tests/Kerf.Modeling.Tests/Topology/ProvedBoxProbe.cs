// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Modeling.Tests.Examples.Build123d;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

// Inside the namespace, so they win over the modelling layer's own Box, Shape, Face and Edge
using Box = Kerf.Engine.Geometry.Bounds.Box;
using Shape = Kerf.Topology.Shape;
using Face = Kerf.Topology.Face;
using Edge = Kerf.Topology.Edge;

/// <summary>
/// K-40b PR 1's timing probe (docs/optimal-box-design.md): the proved core against today's numerical search
/// (<c>SurfaceBoxOptimal</c>, <c>CurveBoxOptimal</c>), on the B-spline and Bézier faces and edges of build123d's gallery and
/// of the repository's BRep files, then on synthetic surfaces of degrees 3, 5 and 7, rational and plain; a disc of each
/// gallery face's parameters as the region; and the pcurves' segment index, built and queried. Runs only with
/// <c>KERF_BOX_PROBE=1</c>; it measures, and asserts nothing but that each box holds the search's.
/// </summary>
public class ProvedBoxProbe(ITestOutputHelper output)
{
    private static bool Enabled => Environment.GetEnvironmentVariable("KERF_BOX_PROBE") == "1";

    [Fact]
    public void Probe()
    {
        if (!Enabled)
        {
            output.WriteLine("KERF_BOX_PROBE=1 runs the probe");
            return;
        }
        var gallery = Gallery();
        var files = BrepFiles();
        output.WriteLine($"gallery: {gallery.Count} shapes; BRep files: {files.Count} shapes (the 1,499-file set isn't on this machine)");
        Report("gallery", gallery);
        Report("BRep files", files);
        Synthetic();
        Worst();
    }

    private sealed class Tally
    {
        public int Faces, Edges, Pieces, EdgePieces, Loose, DiscFaces, DiscPieces, DiscLoose, Segments, Queries;
        public double TodaySurface, CoreSurface, TodayCurve, CoreCurve, Disc, Build, Query, ColdSurface, ColdToday;
        public long Allocated, AllocatedToday, PeakBytes;
        public double WorstShort = double.NegativeInfinity;
    }

    private void Report(string name, List<(string Name, Shape Shape)> shapes)
    {
        var t = new Tally();
        foreach (var (_, shape) in shapes)
        {
            foreach (Face face in shape.AllFaces())
            {
                Surface? s = Tool.Surface(face, out _);
                while (s is TrimmedSurface trimmed)
                {
                    s = trimmed.BasisSurface;
                }
                BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
                if (s is BSplineSurface or BezierSurface && u2 > u1 && v2 > v1)
                {
                    FaceTimes(t, s, u1, u2, v1, v2);
                }
                Pcurves(t, face);
            }
            foreach (Edge edge in shape.AllEdges())
            {
                Curve3D? c = Tool.Curve(edge, out _, out double first, out double last);
                while (c is TrimmedCurve3D trimmed)
                {
                    c = trimmed.BasisCurve;
                }
                if (c is BSplineCurve3D or BezierCurve3D && last > first)
                {
                    CurveTimes(t, c, first, last);
                }
            }
        }
        output.WriteLine($"== {name} ==");
        output.WriteLine($"faces (B-spline, Bézier): {t.Faces}; today {Us(t.TodaySurface, t.Faces)} µs a face, core {Us(t.CoreSurface, t.Faces)} µs, "
                         + $"ratio {t.CoreSurface / Math.Max(1e-12, t.TodaySurface):F2}; {(double)t.Pieces / Math.Max(1, t.Faces):F1} pieces a face; "
                         + $"{t.Loose} not tight; most the search's box reaches past the core's {t.WorstShort:G3}");
        output.WriteLine($"  cold first call: today {Us(t.ColdToday, t.Faces)} µs, core {Us(t.ColdSurface, t.Faces)} µs; allocated a face: today "
                         + $"{t.AllocatedToday / Math.Max(1, t.Faces) / 1024.0:F0} KB, core {t.Allocated / Math.Max(1, t.Faces) / 1024.0:F0} KB; "
                         + $"most array bytes a search held {t.PeakBytes / 1024.0:F0} KB");
        output.WriteLine($"edges (B-spline, Bézier): {t.Edges}; today {Us(t.TodayCurve, t.Edges)} µs an edge, core {Us(t.CoreCurve, t.Edges)} µs, "
                         + $"ratio {t.CoreCurve / Math.Max(1e-12, t.TodayCurve):F2}; {(double)t.EdgePieces / Math.Max(1, t.Edges):F1} pieces an edge");
        output.WriteLine($"disc of each face's parameters: {t.DiscFaces} faces, {Us(t.Disc, t.DiscFaces)} µs a face, {(double)t.DiscPieces / Math.Max(1, t.DiscFaces):F1} pieces, {t.DiscLoose} not tight");
        output.WriteLine($"pcurve segments: {t.Segments}; index built in {Us(t.Build, Math.Max(1, t.Faces + t.DiscFaces))} µs a face (all faces: {t.Build * 1e3:F1} ms), "
                         + $"{t.Queries} queries at {t.Query / Math.Max(1, t.Queries) * 1e6:F2} µs each");
    }

    private static string Us(double seconds, int count) => (seconds / Math.Max(1, count) * 1e6).ToString("F1");

    // The time of one call, warm: the least of a few runs of enough repetitions to take a millisecond
    private static double Time(Action action)
    {
        action();
        int reps = 1;
        var sw = Stopwatch.StartNew();
        action();
        double once = Math.Max(1e-7, sw.Elapsed.TotalSeconds);
        reps = (int)Math.Clamp(1e-3 / once, 1, 1000);
        double best = double.PositiveInfinity;
        for (int round = 0; round < 3; round++)
        {
            sw.Restart();
            for (int i = 0; i < reps; i++)
            {
                action();
            }
            best = Math.Min(best, sw.Elapsed.TotalSeconds / reps);
        }
        return best;
    }

    private static Box Today(Surface s, double u1, double u2, double v1, double v2) => s switch
    {
        BSplineSurface b => new BSplineSurfaceBounds(b).BoxOptimal(u1, u2, v1, v2, 0),
        BezierSurface z => new BezierSurfaceBounds(z).BoxOptimal(u1, u2, v1, v2, 0),
        _ => new Box(),
    };

    private static ProvedBox? Core(Surface s, double u1, double u2, double v1, double v2, IUvRegion? region = null, ProvedBudget? budget = null) => s switch
    {
        BSplineSurface b => ProvedBounds.Surface(b, u1, u2, v1, v2, region, budget: budget),
        BezierSurface z => ProvedBounds.Surface(z, u1, u2, v1, v2, region, budget: budget),
        _ => null,
    };

    private static void FaceTimes(Tally t, Surface s, double u1, double u2, double v1, double v2)
    {
        // The first call on this face, cold, and the bytes one call allocates
        var cold = Stopwatch.StartNew();
        long before = GC.GetAllocatedBytesForCurrentThread();
        ProvedBox? box = Core(s, u1, u2, v1, v2);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        double coldCore = cold.Elapsed.TotalSeconds;
        if (box is null)
        {
            return;
        }
        cold.Restart();
        before = GC.GetAllocatedBytesForCurrentThread();
        Box today = Today(s, u1, u2, v1, v2);
        t.AllocatedToday += GC.GetAllocatedBytesForCurrentThread() - before;
        t.ColdToday += cold.Elapsed.TotalSeconds;
        t.ColdSurface += coldCore;
        t.Allocated += allocated;
        t.PeakBytes = Math.Max(t.PeakBytes, box.PeakBytes);
        t.Faces++;
        t.Pieces += box.Pieces;
        t.Loose += box.IsTight ? 0 : 1;
        t.TodaySurface += Time(() => Today(s, u1, u2, v1, v2));
        t.CoreSurface += Time(() => Core(s, u1, u2, v1, v2));
        // How far today's search reaches past the core's box (it holds the face only up to its own error): positive where
        // the search went further, which a proved box must never be short of
        today.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        double[] lo = [xmin, ymin, zmin], hi = [xmax, ymax, zmax];
        for (int k = 0; k < 3; k++)
        {
            // The search grows its box by Confusion; take that back off before comparing
            t.WorstShort = Math.Max(t.WorstShort, Math.Max(box.Outer[k] - (lo[k] + 1e-7), (hi[k] - 1e-7) - box.Outer[3 + k]));
        }
        // A disc in the middle of its parameters
        var disc = new Disc(0.5 * (u1 + u2), 0.5 * (v1 + v2), 0.4 * (u2 - u1), 0.4 * (v2 - v1));
        ProvedBox? inDisc = Core(s, u1, u2, v1, v2, disc);
        if (inDisc is not null)
        {
            t.DiscFaces++;
            t.DiscPieces += inDisc.Pieces;
            t.DiscLoose += inDisc.IsTight ? 0 : 1;
            t.Disc += Time(() => Core(s, u1, u2, v1, v2, disc));
        }
    }

    private static void CurveTimes(Tally t, Curve3D c, double first, double last)
    {
        ProvedBox? box = c switch
        {
            BSplineCurve3D b => ProvedBounds.Curve(b, first, last),
            BezierCurve3D z => ProvedBounds.Curve(z, first, last),
            _ => null,
        };
        if (box is null)
        {
            return;
        }
        t.Edges++;
        t.EdgePieces += box.Pieces;
        t.TodayCurve += Time(() => _ = c switch
        {
            BSplineCurve3D b => new BSplineCurveBounds(b).BoxOptimal(first, last, 0),
            BezierCurve3D z => new BezierCurveBounds(z).BoxOptimal(first, last, 0),
            _ => new Box(),
        });
        t.CoreCurve += Time(() => _ = c switch
        {
            BSplineCurve3D b => ProvedBounds.Curve(b, first, last),
            BezierCurve3D z => ProvedBounds.Curve(z, first, last),
            _ => null,
        });
    }

    private static void Pcurves(Tally t, Face face)
    {
        var segments = new List<UvSegment>();
        foreach (Edge edge in face.AllEdges())
        {
            Curve2D? pc = Tool.CurveOnSurface(edge, face, out double first, out double last);
            if (pc is null || PcurveSegments.Of(pc, first, last) is not { } some)
            {
                return;
            }
            segments.AddRange(some);
        }
        if (segments.Count == 0)
        {
            return;
        }
        t.Segments += segments.Count;
        t.Build += Time(() => _ = new SegmentIndex(segments));
        var index = new SegmentIndex(segments);
        double u0 = segments.Min(s => s.UMin), u1 = segments.Max(s => s.UMax), v0 = segments.Min(s => s.VMin), v1 = segments.Max(s => s.VMax);
        var rng = new Random(1);
        var rects = Enumerable.Range(0, 200).Select(_ =>
        {
            double a = u0 + (u1 - u0) * rng.NextDouble(), b = v0 + (v1 - v0) * rng.NextDouble();
            return (a, a + 0.05 * (u1 - u0), b, b + 0.05 * (v1 - v0));
        }).ToArray();
        var found = new List<int>();
        t.Query += Time(() =>
        {
            foreach (var (a, b, c, d) in rects)
            {
                found.Clear();
                index.Query(a, b, c, d, found);
            }
        });
        t.Queries += rects.Length;
    }

    // Synthetic surfaces of degrees 3, 5 and 7, rational (weights 0.01 to 100) and plain, over a whole range and a part
    private void Synthetic()
    {
        output.WriteLine("== synthetic: degree, rational; µs a face today and with the core, pieces, not tight ==");
        foreach (int p in new[] { 3, 5, 7 })
        {
            foreach (bool rational in new[] { false, true })
            {
                double today = 0, core = 0;
                int pieces = 0, loose = 0, n = 0;
                for (int seed = 0; seed < 8; seed++)
                {
                    BSplineSurface s = Sheet(seed, p, rational);
                    foreach (var (u1, u2, v1, v2) in new[] { (0.0, 4.0, 0.0, 2.0), (0.7, 2.9, 0.3, 1.6) })
                    {
                        ProvedBox box = ProvedBounds.Surface(s, u1, u2, v1, v2)!;
                        pieces += box.Pieces;
                        loose += box.IsTight ? 0 : 1;
                        today += Time(() => _ = new BSplineSurfaceBounds(s).BoxOptimal(u1, u2, v1, v2, 0));
                        core += Time(() => _ = ProvedBounds.Surface(s, u1, u2, v1, v2));
                        n++;
                    }
                }
                output.WriteLine($"degree {p}, {(rational ? "rational" : "plain")}: today {today / n * 1e6:F1} µs, core {core / n * 1e6:F1} µs "
                                 + $"(ratio {core / today:F2}), {(double)pieces / n:F1} pieces, {loose} of {n} not tight");
            }
        }
    }

    // The worst case for memory: a rational degree-7 search that can't close (drops off, a negative ε), so it
    // uses the whole budget
    private void Worst()
    {
        BSplineSurface s = Sheet(3, 7, rational: true);
        long before = GC.GetAllocatedBytesForCurrentThread();
        var sw = Stopwatch.StartNew();
        ProvedBox box = ProvedBounds.Surface(s, 0, 4, 0, 2, budget: new ProvedBudget(Epsilon: -1, Drops: false))!;
        double seconds = sw.Elapsed.TotalSeconds;
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        output.WriteLine($"worst case, degree 7 rational, exhausted {box.Exhausted}: {box.Pieces} pieces, {seconds * 1e3:F0} ms, "
                         + $"peak array bytes held {box.PeakBytes / 1048576.0:F1} MB, allocated {allocated / 1048576.0:F0} MB");
    }

    private static BSplineSurface Sheet(int seed, int p, bool rational)
    {
        var rng = new Random(seed);
        const int spans = 4;
        double[] uKnots = [0, 1, 2, 3, 4], vKnots = [0, 1, 2];
        int[] uMults = [p + 1, 1, 1, 1, p + 1], vMults = [p + 1, 1, p + 1];
        int nu = spans + p, nv = 2 + p;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                poles[i * nv + j] = new Point3D(10.0 * i / nu + rng.NextDouble(), 10.0 * j / nv + rng.NextDouble(), 4 * (rng.NextDouble() - 0.5));
                weights[i * nv + j] = rational ? Math.Pow(10, -2 + 4 * rng.NextDouble()) : 1;
            }
        }
        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, vKnots, uMults, vMults, p, p, weights: rational ? new Grid<double>(weights, nu, nv) : default);
    }

    private static List<(string, Shape)> Gallery()
    {
        var parts = new List<(string, Func<object>)>
        {
            ("toy truck", () => GalleryTests.ToyTruck().Body), ("tea cup", GalleryTests.TeaCup), ("vase", GalleryTests.Vase),
            ("key cap", GalleryTests.KeyCap), ("lego", GalleryTests.Lego), ("pillow block", GalleryTests.PillowBlock),
            ("cast bearing unit", GalleryTests.CastBearingUnit), ("din rail", GalleryTests.DinRail), ("loft", GalleryTests.Loft),
            ("handle", GalleryTests.Handle), ("boxes on faces", GalleryTests.BoxesOnFaces), ("multiple workplanes", GalleryTests.MultipleWorkplanes),
            ("intersecting pipes", GalleryTests.IntersectingPipes), ("circuit board", GalleryTests.CircuitBoard), ("spring", GalleryTests.Spring),
            ("pegboard hook", GalleryTests.PegboardHook), ("heat exchanger", () => GalleryTests.HeatExchanger().Exchanger),
        };
        var shapes = new List<(string, Shape)>();
        foreach (var (name, make) in parts)
        {
            try
            {
                if (make() is Kerf.Topology.IShape part && !part.AsShape().IsDefault)
                {
                    shapes.Add((name, part.AsShape()));
                }
            }
            catch (Exception)
            {
                // An example that doesn't build here isn't the probe's business
            }
        }
        return shapes;
    }

    private static List<(string, Shape)> BrepFiles()
    {
        string? dir = AppContext.BaseDirectory;
        while (dir is not null && !File.Exists(Path.Combine(dir, "Kerf.slnx")))
        {
            dir = Path.GetDirectoryName(dir);
        }
        var shapes = new List<(string, Shape)>();
        if (dir is null)
        {
            return shapes;
        }
        foreach (string file in Directory.EnumerateFiles(dir, "*.brep", SearchOption.AllDirectories))
        {
            if (file.Contains("/bin/", StringComparison.Ordinal) || file.Contains("Damaged", StringComparison.Ordinal))
            {
                continue;
            }
            try
            {
                using var reader = new StreamReader(file);
                BrepTools.Read(out Shape shape, reader);
                if (!shape.IsDefault)
                {
                    shapes.Add((Path.GetFileName(file), shape));
                }
            }
            catch (Exception)
            {
                // A file the reader refuses isn't the probe's business
            }
        }
        return shapes;
    }

    private sealed class Disc(double cu, double cv, double ru, double rv) : IUvRegion
    {
        public RegionAnswer Classify(double u0, double u1, double v0, double v1)
        {
            double du = Math.Max(Math.Max(u0 - cu, 0), cu - u1) / ru, dv = Math.Max(Math.Max(v0 - cv, 0), cv - v1) / rv;
            if (du * du + dv * dv > 1 + 1e-12)
            {
                return RegionAnswer.Out;
            }
            double fu = Math.Max(Math.Abs(u0 - cu), Math.Abs(u1 - cu)) / ru, fv = Math.Max(Math.Abs(v0 - cv), Math.Abs(v1 - cv)) / rv;
            return fu * fu + fv * fv < 1 - 1e-12 ? RegionAnswer.In : RegionAnswer.Undecided;
        }
    }
}
