// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// BRepMAT2d_Explorer, BRepMAT2d_BisectingLocus and BRepMAT2d_LinkTopoBilo against native OCCT's results recorded
/// by tools/matrec (<see cref="MatRecordings"/>): the explorer's contours, the graph's counts, every arc (its elements,
/// nodes and bisector: kind, bounds, points), node and basic element, and the links to the face's edges and vertices,
/// every double bit for bit, and the exceptions where native throws.
/// </summary>
public class BRepMAT2d_NativeTests(ITestOutputHelper theOutput)
{
    [Fact]
    public void Recording_HasEveryKind()
    {
        List<MatRecordings.Case> aCases = MatRecordings.Cases;
        Assert.True(aCases.Count >= 400);
        string[] aAll = aCases.SelectMany(c => c.Native).ToArray();
        foreach (string aKind in new[] { "Bisector_BisecAna", "Bisector_BisecPC", "Bisector_BisecCC" })
        {
            Assert.Contains(aAll, t => t.EndsWith("T:" + aKind, StringComparison.Ordinal));
        }
        Assert.Contains(aCases, c => c.Input.Contains(" O ", StringComparison.Ordinal));
        Assert.Contains(aCases, c => c.Input.Contains(" W 0 ", StringComparison.Ordinal));
        Assert.Contains(aCases, c => c.Input.StartsWith("M L 0 0 2 ", StringComparison.Ordinal));
        Assert.Contains(aAll, t => t == "done:1");
    }

    [Fact]
    public void EveryCase_BitIdentical()
    {
        // With 8.0.1's inflections and roots on a sample (decision 2423); without them, the maps below
        using IDisposable aNativeRoots = global::Kerf.Engine.Numerics.NativeSampledRoots.Scope();
        using IDisposable aNativeInflections = global::Kerf.Engine.Geometry.Properties.NativeInflections.Scope();
        using IDisposable aNativeBisectors = global::Kerf.Engine.Offsets.Bisectors.NativeBisectors.Scope();
        int aNbDiff = 0, aNbIntended = 0;
        foreach (MatRecordings.Case aCase in MatRecordings.Cases)
        {
            List<string> aPort = MatRecordings.Run(aCase.Input);
            if (IsOneClosedEdge(aCase, aPort))
            {
                aNbIntended++;
                continue;
            }
            if (!aPort.SequenceEqual(aCase.Native))
            {
                aNbDiff++;
                if (aNbDiff <= 20)
                {
                    int i = 0;
                    while (i < Math.Min(aPort.Count, aCase.Native.Length) && aPort[i] == aCase.Native[i])
                    {
                        i++;
                    }
                    theOutput.WriteLine(aCase.Input);
                    theOutput.WriteLine("  native: " + string.Join(' ', aCase.Native.Skip(i).Take(4)));
                    theOutput.WriteLine("  port:   " + string.Join(' ', aPort.Skip(i).Take(4)));
                }
            }
        }
        theOutput.WriteLine($"{MatRecordings.Cases.Count} cases, {aNbIntended} intended differences, {aNbDiff} different");
        Assert.Equal(0, aNbDiff);
    }

    // Decision 2423: the inflections that cut the curves, found by a continuous function and at a G1 join where the
    // concavity changes, and a sample exactly on its target a root, move these maps off native's, every one of them an
    // inflection's parameter in its last bits (0.5 for native's 0.49999999999999994 on an S curve) and what follows from
    // it, the graph the same; any other map that moves shows here
    [Fact]
    public void The_inflections_move_45_maps_in_their_last_bits()
    {
        using IDisposable aNativeBisectors = global::Kerf.Engine.Offsets.Bisectors.NativeBisectors.Scope();
        int aNbDiff = 0, aNbOtherGraph = 0;
        foreach (MatRecordings.Case aCase in MatRecordings.Cases)
        {
            List<string> aPort = MatRecordings.Run(aCase.Input);
            if (IsOneClosedEdge(aCase, aPort) || aPort.SequenceEqual(aCase.Native))
            {
                continue;
            }

            aNbDiff++;
            if (aPort.Count != aCase.Native.Length
                || aPort.Zip(aCase.Native).Any(p => p.First.Split(':')[0] != p.Second.Split(':')[0]))
            {
                aNbOtherGraph++;
                theOutput.WriteLine(aCase.Input);
            }
        }

        Assert.Equal(45, aNbDiff);
        Assert.Equal(0, aNbOtherGraph);
    }

    // Decision 83306: the maps with a half-line standing in for a bisector at a corner of a curve, now to the side asked for.
    // Turned the other way it met nothing, and an edge could be taken for gone: no map has fewer arcs than native's, and five
    // have one or more that native's lack
    [Fact]
    public void Half_lines_to_the_side_asked_for_keep_arcs_that_maps_lost()
    {
        using IDisposable aNativeRoots = global::Kerf.Engine.Numerics.NativeSampledRoots.Scope();
        using IDisposable aNativeInflections = global::Kerf.Engine.Geometry.Properties.NativeInflections.Scope();
        int aNbDiff = 0, aNbMore = 0;
        foreach (MatRecordings.Case aCase in MatRecordings.Cases)
        {
            List<string> aPort = MatRecordings.Run(aCase.Input);
            if (IsOneClosedEdge(aCase, aPort) || aPort.SequenceEqual(aCase.Native))
            {
                continue;
            }
            aNbDiff++;
            int aNow = Arcs(aPort), aThen = Arcs(aCase.Native);
            Assert.True(aNow >= aThen, aCase.Input);
            aNbMore += aNow > aThen ? 1 : 0;
        }
        Assert.Equal(11, aNbDiff);
        Assert.Equal(5, aNbMore);

        static int Arcs(IEnumerable<string> theMap) =>
            int.Parse(theMap.First(t => t.StartsWith("g:", StringComparison.Ordinal))[2..].Split(',')[0], System.Globalization.CultureInfo.InvariantCulture);
    }

    // Plan 3.2's third level (occt-issues.md, unit 5M's MAT2d_Mat2d::CreateMat row; Kerf unit 10K1, decision 1438): a
    // contour of one closed edge, where native crashed in Compute, is a map that isn't done.
    private static bool IsOneClosedEdge(MatRecordings.Case theCase, List<string> thePort)
    {
        int i = Array.IndexOf(theCase.Native, "compute:!SEH");
        return i >= 0 && i < thePort.Count && thePort[i] == "done:0" && theCase.Input.Contains(" 1 O ", StringComparison.Ordinal)
               && thePort.Take(i).SequenceEqual(theCase.Native.Take(i));
    }

    [Fact]
    public void Replay_IsDeterministic()
    {
        foreach (MatRecordings.Case aCase in MatRecordings.Cases.Where((c, i) => i % 5 == 0))
        {
            Assert.Equal(MatRecordings.Run(aCase.Input), MatRecordings.Run(aCase.Input));
        }
    }
}
