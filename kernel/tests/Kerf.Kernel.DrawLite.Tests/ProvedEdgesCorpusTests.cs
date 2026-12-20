// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Diagnostics;
using Kerf.Engine;
using Kerf.Engine.Approximation;
using Kerf.Engine.Collections;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Kernel.DrawLite;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Decision 98301 (lane BPE2), opt-in (<c>KERF_PROVED_EDGES_CORPUS=1</c>; <c>KERF_PROVED_EDGES_FILTER</c> narrows the
/// cases by id): OCCT's corpus cases using the Boolean commands, each Boolean's new edges proved against their faces
/// (<see cref="SectionEdgeDistances"/>), and those that touch a curve or surface the proof didn't model before BPE2
/// (surfaces of extrusion and revolution, offset surfaces, periodic B-splines, parabolas, offset curves) counted by
/// their verdict now. A Refuted edge is an understated tolerance, printed with its numbers; none is asserted absent (the
/// corpus's Booleans are OCCT's), but the run fails if a Proved figure is under a dense measure of the distance.
/// </summary>
public class ProvedEdgesCorpusTests(ITestOutputHelper output)
{
    private static readonly string[] s_commands = ["bfuse", "bcut", "bcommon", "btuc", "bopfuse", "bopcut", "bopcommon", "boptuc"];

    private sealed record Found(string Case, string Command, string Kinds, CurveOnSurfaceVerdict Verdict, double Tolerance, double Figure,
                                double Witness, string? Reason, double DenseLargest, double Ms);

    // Whether BPE's proof (before BPE2) modelled the curve or surface: lines, conics but parabolas, non-periodic
    // B-splines and Béziers; the elementary surfaces and non-periodic B-spline and Bézier surfaces; through trims
    private static string? NewKind(Curve3D curve)
    {
        while (curve is TrimmedCurve3D t)
        {
            curve = t.BasisCurve;
        }

        return curve switch
        {
            ParabolaCurve3D => "parabola",
            OffsetCurve3D => "offset curve",
            BSplineCurve3D { IsPeriodic: true } => "periodic B-spline curve",
            _ => null,
        };
    }

    private static string? NewKind(Curve2D curve)
    {
        while (curve is TrimmedCurve2D t)
        {
            curve = t.BasisCurve;
        }

        return curve switch
        {
            ParabolaCurve2D => "2D parabola",
            OffsetCurve2D => "2D offset curve",
            BSplineCurve2D { IsPeriodic: true } => "periodic 2D B-spline",
            _ => null,
        };
    }

    private static string? NewKind(Surface surface)
    {
        while (surface is TrimmedSurface t)
        {
            surface = t.BasisSurface;
        }

        return surface switch
        {
            ExtrusionSurface => "extrusion",
            RevolutionSurface => "revolution",
            OffsetSurface => "offset surface",
            BSplineSurface { IsUPeriodic: true } or BSplineSurface { IsVPeriodic: true } => "periodic B-spline surface",
            _ => null,
        };
    }

    // The new kinds an edge touches on its faces
    private static string Kinds(Edge edge, IEnumerable<Face> faces)
    {
        var kinds = new SortedSet<string>(StringComparer.Ordinal);
        if (Tool.Curve(edge, out _, out _) is { } c && NewKind(c) is { } k)
        {
            kinds.Add(k);
        }

        foreach (Face face in faces)
        {
            if (Tool.Surface(face, out _) is { } s && NewKind(s) is { } ks)
            {
                kinds.Add(ks);
            }

            foreach (Edge side in Tool.IsClosed(edge, face) ? [edge, edge.Reversed()] : new[] { edge })
            {
                if (Tool.CurveOnSurface(side, face, out _, out _) is { } p && NewKind(p) is { } kp)
                {
                    kinds.Add(kp);
                }
            }
        }

        return string.Join(" + ", kinds);
    }

    // The largest |C(t) − S(c(t))| at 2000 even points and every local peak refined (in doubles): an independent check
    // that a Proved figure is not under the distance
    private static double Dense(Edge edge, IEnumerable<Face> faces)
    {
        Curve3D curve = Tool.Curve(edge, out Placement cp, out double first, out double last)!;
        double largest = 0;
        foreach (Face face in faces)
        {
            Surface surface = Tool.Surface(face, out Placement sp)!;
            foreach (Edge side in Tool.IsClosed(edge, face) ? [edge, edge.Reversed()] : new[] { edge })
            {
                Curve2D? onSurface = Tool.CurveOnSurface(side, face, out _, out _);
                if (onSurface is null)
                {
                    continue;
                }

                double F(double t)
                {
                    try
                    {
                        Point3D c = curve.Value(t);
                        if (!cp.IsIdentity)
                        {
                            c = c.Transformed(cp.Transform);
                        }

                        Point2D uv = onSurface.Value(t);
                        Point3D s = surface.Value(uv.X, uv.Y);
                        if (!sp.IsIdentity)
                        {
                            s = s.Transformed(sp.Transform);
                        }

                        return c.DistanceTo(s);
                    }
                    catch (Exception caught) when (caught is not OutOfMemoryException)
                    {
                        return 0;
                    }
                }

                const int n = 2000;
                double[] ds = new double[n + 1];
                for (int i = 0; i <= n; i++)
                {
                    ds[i] = F(first + ((last - first) * i / n));
                    largest = Math.Max(largest, ds[i]);
                }

                for (int i = 1; i < n; i++)
                {
                    if (ds[i] >= ds[i - 1] && ds[i] >= ds[i + 1])
                    {
                        double lo = first + ((last - first) * (i - 1) / n), hi = first + ((last - first) * (i + 1) / n);
                        for (int step = 0; step < 50; step++)
                        {
                            double m1 = lo + ((hi - lo) * 0.382), m2 = lo + ((hi - lo) * 0.618);
                            if (F(m1) > F(m2))
                            {
                                hi = m2;
                            }
                            else
                            {
                                lo = m1;
                            }
                        }

                        largest = Math.Max(largest, F(0.5 * (lo + hi)));
                    }
                }
            }
        }

        return largest;
    }

    // The Boolean's new edges (no input holds them, as SectionEdgeDistances takes them) that touch a newly modelled
    // kind, each proved (EdgeDistances.Prove, as SectionEdgeDistances does) and timed
    private static void Prove(string caseId, string command, in Shape result, List<Shape> inputs, ConcurrentBag<Found> found)
    {
        var old = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        foreach (Shape input in inputs)
        {
            for (var explorer = new Explorer(input, ShapeKind.Edge); explorer.More(); explorer.Next())
            {
                if (explorer.Current().TShape() is { } tshape)
                {
                    old.Add(tshape);
                }
            }
        }

        var faces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndUniqueAncestors(result, ShapeKind.Edge, ShapeKind.Face, faces);
        for (int i = 0; i < faces.Count; i++)
        {
            Shape shape = faces.KeyAt(i);
            if (shape.TShape() is { } tshape && old.Contains(tshape))
            {
                continue;
            }

            Edge edge = ShapeCasts.Edge(shape);
            List<Face> ofEdge = [.. faces.ValueAt(i).Select(s => ShapeCasts.Face(s))];
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out _, out _) is null)
            {
                continue;
            }

            string kinds = Kinds(edge, ofEdge);
            if (kinds.Length == 0)
            {
                continue;
            }

            var clock = Stopwatch.StartNew();
            EdgeDistance? d = EdgeDistances.Prove(edge, ofEdge);
            double ms = clock.Elapsed.TotalMilliseconds;
            if (d is null)
            {
                continue;
            }

            found.Add(new Found(caseId, command, kinds, d.Verdict, d.Tolerance, d.Distance.Value, d.Witness, d.Reason,
                                d.Verdict == CurveOnSurfaceVerdict.Proved ? Dense(edge, ofEdge) : 0, ms));
        }
    }

    // Each Boolean command wrapped: the original renamed, the new one runs it, then proves the result's new edges
    private static void Wrap(DrawInterpreter interpreter, string caseId, ConcurrentBag<Found> found)
    {
        foreach (string command in s_commands)
        {
            if (!interpreter.HasCommand(command))
            {
                continue;
            }

            string original = command + "_bpe2";
            interpreter.Eval($"rename {command} {original}");
            interpreter.Register(command, (i, a) =>
            {
                string text = i.Eval(string.Join(' ', new[] { original }.Concat(a.Skip(1).Select(w => TclList.Quote(w)))));
                try
                {
                    Shape result = i.GetShape(a.Count > 1 ? a[1] : "");
                    List<Shape> inputs = command.StartsWith("bop", StringComparison.Ordinal)
                        ? [.. BOPTestObjects.Of(i).BopPaveFiller?.Arguments() ?? new NCollection_List<Shape>()]
                        : a.Count >= 4 ? [i.GetShape(a[2]), i.GetShape(a[3])] : [];
                    if (!result.IsDefault && inputs.Count > 0)
                    {
                        Prove(caseId, command, result, inputs, found);
                    }
                }
                catch (Exception caught) when (caught is not OutOfMemoryException)
                {
                    found.Add(new Found(caseId, command, "failed: " + caught.GetType().Name + ": " + caught.Message, CurveOnSurfaceVerdict.Unproved, 0, 0, 0, null, 0, 0));
                }

                return text;
            });
        }
    }

    [Fact]
    public void Booleans_new_edges_on_the_newly_modelled_kinds()
    {
        if (Environment.GetEnvironmentVariable("KERF_PROVED_EDGES_CORPUS") != "1" || !SharedCorpus.Exists)
        {
            output.WriteLine("opt-in: KERF_PROVED_EDGES_CORPUS=1");
            return;
        }

        string? filter = Environment.GetEnvironmentVariable("KERF_PROVED_EDGES_FILTER");
        List<DrawTestCase> cases = [.. SharedCorpus.Scans.Where(s => s.IsRunnable && s_commands.Any(s.Commands.Contains)).Select(s => s.Case)
                                                   .Where(c => string.IsNullOrEmpty(filter) || c.Id.Contains(filter, StringComparison.Ordinal))
                                                   .Where(c => !DrawCheapGapsCorpusTests.MeasuresMemory(SharedCorpus.Scans.First(s => s.Case == c)))];
        output.WriteLine($"{cases.Count} runnable cases use the Boolean commands");
        var found = new ConcurrentBag<Found>();
        var clock = Stopwatch.StartNew();
        cases.AsParallel().WithDegreeOfParallelism(6).ForAll(c =>
            SharedCorpus.Corpus.RunAndCheck(c, DrawResourcesTests.ResourcesDirectory, DrawCorpusTests.DataPath,
                                            TimeSpan.FromSeconds(DrawCorpusTests.CorpusTimeLimitSeconds), i => Wrap(i, c.Id, found)));
        output.WriteLine($"ran in {clock.Elapsed.TotalSeconds:F0} s");
        List<Found> all = [.. found.OrderBy(f => f.Case, StringComparer.Ordinal)];
        foreach (IGrouping<string, Found> group in all.GroupBy(f => f.Kinds).OrderBy(g => g.Key, StringComparer.Ordinal))
        {
            output.WriteLine($"{group.Key}: {group.Count()} edges: " +
                             string.Join(", ", group.GroupBy(f => f.Verdict).OrderBy(g => g.Key).Select(g => $"{g.Key} {g.Count()}")));
        }

        output.WriteLine($"cases with such edges: {all.Select(f => f.Case).Distinct().Count()}; edges {all.Count}: " +
                         string.Join(", ", all.GroupBy(f => f.Verdict).OrderBy(g => g.Key).Select(g => $"{g.Key} {g.Count()}")));
        output.WriteLine($"proof time over those edges: {all.Sum(f => f.Ms):F0} ms (Debug, 6 cases at once)");
        foreach (Found f in all.Where(f => f.Verdict is CurveOnSurfaceVerdict.Refuted))
        {
            output.WriteLine($"REFUTED {f.Case} {f.Command} [{f.Kinds}]: tolerance {f.Tolerance:R}, proved reached {f.Witness:R} ({f.Reason})");
        }

        foreach (Found f in all.Where(f => f.Verdict is CurveOnSurfaceVerdict.Unproved or CurveOnSurfaceVerdict.Unsupported).Take(60))
        {
            output.WriteLine($"  {f.Verdict} {f.Case} {f.Command} [{f.Kinds}]: tolerance {f.Tolerance:G6}, witness {f.Witness:G6}: {f.Reason}");
        }

        List<Found> under = [.. all.Where(f => f.Verdict == CurveOnSurfaceVerdict.Proved && f.DenseLargest > f.Figure)];
        foreach (Found f in under)
        {
            output.WriteLine($"UNDER {f.Case} {f.Command} [{f.Kinds}]: proved {f.Figure:R} < dense {f.DenseLargest:R}");
        }

        Assert.Empty(under);
    }
}
