// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Bisector_Bisec and Bisector_Inter against native OCCT's results recorded by tools/bisrec
/// (<see cref="BisectorRecordings"/>): the kind of every bisector, its bounds, intervals and extensions, seven points
/// and first derivatives along it and the parameter of its middle point, and the intersection points of neighbouring
/// bisectors, every double bit for bit.
/// </summary>
public class Bisector_NativeTests(ITestOutputHelper theOutput)
{
    [Fact]
    public void Recording_HasEveryKind()
    {
        List<BisectorRecordings.Case> aCases = BisectorRecordings.Cases;
        Assert.True(aCases.Count > 1000);
        string[] aAll = aCases.SelectMany(c => c.Native).ToArray();
        Assert.Contains("T:Bisector_BisecAna", aAll);
        Assert.Contains("T:Bisector_BisecPC", aAll);
        Assert.Contains("T:Bisector_BisecCC", aAll);
        foreach (string aConic in new[] { "Line", "Circle", "Ellipse", "Parabola", "Hyperbola" })
        {
            Assert.Contains("G:Geom2d_" + aConic, aAll);
        }
        Assert.Contains("iNP:1", aAll);
        Assert.Contains("iNP:2", aAll);
    }

    [Fact]
    public void EveryCase_BitIdentical()
    {
        // As 8.0.1 has them; without the scope, the cases below
        using IDisposable aNativeBisectors = global::Kerf.Engine.Offsets.Bisectors.NativeBisectors.Scope();
        int aNbDiff = 0;
        foreach (BisectorRecordings.Case aCase in BisectorRecordings.Cases)
        {
            List<string> aPort = BisectorRecordings.Run(aCase.Input);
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
        theOutput.WriteLine($"{BisectorRecordings.Cases.Count} cases, {aNbDiff} different");
        Assert.Equal(0, aNbDiff);
    }

    // Decision 83306: the cases that move off native's, each a bisector that was a half-line standing in for one taken for
    // empty: now the bisector itself, or the half-line turned to the side asked for
    [Fact]
    public void Only_half_lines_that_stood_in_for_a_bisector_move()
    {
        int aNbDiff = 0;
        foreach (BisectorRecordings.Case aCase in BisectorRecordings.Cases)
        {
            List<string> aPort = BisectorRecordings.Run(aCase.Input);
            if (aPort.SequenceEqual(aCase.Native))
            {
                continue;
            }
            aNbDiff++;
            theOutput.WriteLine(aCase.Input);
            theOutput.WriteLine("  native: " + string.Join(' ', aCase.Native.Take(14)));
            theOutput.WriteLine("  port:   " + string.Join(' ', aPort.Take(14)));
        }
        Assert.Equal(-1, aNbDiff);
    }

    [Fact]
    public void Replay_IsDeterministic()
    {
        foreach (BisectorRecordings.Case aCase in BisectorRecordings.Cases.Where((c, i) => i % 7 == 0))
        {
            Assert.Equal(BisectorRecordings.Run(aCase.Input), BisectorRecordings.Run(aCase.Input));
        }
    }
}
