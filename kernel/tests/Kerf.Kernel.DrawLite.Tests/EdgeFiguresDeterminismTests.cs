// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Decision 99304: what <see cref="EdgeFigures"/> can't measure states nothing, with why, and is the same on every run.
/// bugs/moddata_3/bug25971's restored face has edges with no curve on it, which read Measured +∞ (and so understated);
/// an infinite prism's edges read Measured 2e100, the curves evaluated at the kernel's infinity.
/// </summary>
public class EdgeFiguresDeterminismTests(ITestOutputHelper output)
{
    private static string Data(string theName) =>
        Directory.EnumerateFiles(DrawResourcesTests.OcctTestDataDirectory, theName, SearchOption.AllDirectories).First();

    private static Shape Restored(string theName)
    {
        DrawInterpreter anInterpreter = SharedCorpus.NewInterpreter();
        anInterpreter.Eval($"brestore {TclList.Quote(Data(theName).Replace('\\', '/'))} a");
        return anInterpreter.GetShape("a");
    }

    private static List<string> Figures(Shape theShape)
    {
        var aByEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var anOrder = new List<Edge>();
        foreach (Face aFace in theShape.SubShapes<Face>())
        {
            foreach (Edge anEdge in aFace.SubShapes<Edge>())
            {
                if (!aByEdge.TryGetValue(anEdge.AsShape(), out List<Face>? aList))
                {
                    aByEdge[anEdge.AsShape()] = aList = [];
                    anOrder.Add(anEdge);
                }

                aList.Add(aFace);
            }
        }

        return [.. anOrder.Select(e => EdgeFigures.Of(e, aByEdge[e.AsShape()]).Value is var f
                                         ? $"{f.Distance.Value:R} {f.Distance.Basis} {f.Reason}" : "")];
    }

    [Fact]
    public void Bug25971s_edge_figures_are_the_same_on_every_run_alone_and_side_by_side()
    {
        if (!SharedCorpus.Exists)
        {
            return;
        }

        List<string> aFirst = Figures(Restored("bug25971_a_328_1.brep"));
        output.WriteLine(string.Join("\n", aFirst));
        for (int i = 0; i < 5; i++)
        {
            Assert.Equal(aFirst, Figures(Restored("bug25971_a_328_1.brep")));
        }

        // side by side, each run its own shape, as the corpus runs its cases
        List<string>[] aSides = [.. Enumerable.Range(0, 16).AsParallel().WithDegreeOfParallelism(8).Select(_ => Figures(Restored("bug25971_a_328_1.brep")))];
        Assert.All(aSides, s => Assert.Equal(aFirst, s));
        // nothing measured is no figure, with why: never an infinite Measured one
        Assert.Equal(3, aFirst.Count(f => f.EndsWith("no curve on a face to measure", StringComparison.Ordinal)));
        Assert.DoesNotContain(aFirst, f => f.Contains("∞", StringComparison.Ordinal) || f.Contains("Infinity", StringComparison.Ordinal));
    }

    [Fact]
    public void An_infinite_prisms_infinite_edges_state_nothing_with_why()
    {
        DrawInterpreter anInterpreter = SharedCorpus.NewInterpreter();
        anInterpreter.Eval("line l 0 0 0 1 0 0; mkedge e l 0 10; prism p e 0 0 1 inf");
        List<string> aFigures = Figures(anInterpreter.GetShape("p"));
        output.WriteLine(string.Join("\n", aFigures));
        Assert.Equal(2, aFigures.Count(f => f.EndsWith("an infinite range: nothing finite to audit", StringComparison.Ordinal)));
        Assert.DoesNotContain(aFigures, f => f.Contains(" Measured", StringComparison.Ordinal));
    }
}
