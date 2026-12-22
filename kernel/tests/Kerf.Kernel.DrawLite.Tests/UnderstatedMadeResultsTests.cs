// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Healing.Analysis;
using Kerf.Kernel.DrawLite;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Lane KMU: OCCT corpus cases whose results Kerf makes stated edges closer to their faces than they are (the assurance
/// gate's ledger, lane GATE). Each result's every edge on a face is now within its tolerance by the every-span measure
/// (decision 97001) and by the proof where it decides (<see cref="EdgeFigures.Of"/>: never AtLeast, a point proved past
/// the tolerance), the case's status unchanged or recorded.
/// </summary>
public class UnderstatedMadeResultsTests(ITestOutputHelper output)
{
    // case, variable, what made the understatement
    public static TheoryData<string, string> Cases => new()
    {
        // a cap's curve on its plane read at a scaled placement's parameter (Tool.CurveOnPlane): 1.26e-3 off, stated 1e-7
        { "bugs/modalg_6/bug26330", "result" },
        // the Booleans' optimizer missing the peak (IntTools ComputeTolerance): x1.002 and x1.008
        { "boolean/cells_test/A1", "r" },
        { "bugs/modalg_7/bug31850_2", "r0" },
        { "boolean/volumemaker/G8", "result" },
        { "feat/featprism/R5", "result" },
        // the pipe's sampled statements: 0.2316 off, stated 0.079 (and since decision 99505 the surface itself, within 4.7e-4)
        { "bugs/modalg_5/bug23706_3", "result" },
        // a face on the plane found through an offset wire kept its edges' 1e-7, 3.9e-7 off
        { "offset/wire_closed_outside_0_075/H3", "res_plane" },
        // a sweep in Draw-lite, which states its faces as OCCT (decision 93202): an edge between two fitted faces stated by 45
        // even points (8.01e-6) lying 9.78e-6 from the second
        { "bugs/modalg_7/bug32444", "r" },
        // a piece of a cone's seam used once (a fuse cut its other side away), drafted off the seam: its new edge kept the
        // modifier's placeholder as a second curve on the cone, 31.6 off (decision 99506)
        { "draft/angle/J9", "result" },
    };

    [Theory]
    [MemberData(nameof(Cases))]
    public void Every_edge_states_at_least_its_distance(string id, string variable)
    {
        if (!SharedCorpus.Exists)
        {
            return;
        }

        DrawTestCase aCase = SharedCorpus.Corpus.Cases().Single(c => c.Id == id);
        DrawInterpreter? anInterpreter = null;
        DrawCaseRun aRun = SharedCorpus.Corpus.RunAndCheck(aCase, DrawResourcesTests.ResourcesDirectory, DrawCorpusTests.DataPath,
                                                           TimeSpan.FromSeconds(DrawCorpusTests.CorpusTimeLimitSeconds), i => anInterpreter = i);
        output.WriteLine($"{id}: {aRun.Status}");
        Assert.True(aRun.Passed || DrawCorpus.KnownDifferences.ContainsKey(id), aRun.Status);
        Shape aShape = anInterpreter!.GetShape(variable);
        Assert.False(aShape.IsDefault);

        var aByEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        foreach (Face aFace in aShape.SubShapes<Face>())
        {
            foreach (Edge anEdge in aFace.SubShapes<Edge>())
            {
                if (!aByEdge.TryGetValue(anEdge.AsShape(), out List<Face>? aFaces))
                {
                    aByEdge[anEdge.AsShape()] = aFaces = [];
                }

                if (!aFaces.Any(f => f.IsSame(aFace.AsShape())))
                {
                    aFaces.Add(aFace);
                }
            }
        }

        int anAudited = 0;
        (double Ratio, double Stated, double Measured) aTightest = default;
        foreach ((Shape aKey, List<Face> aFaces) in aByEdge)
        {
            Edge anEdge = aFaces[0].SubShapes<Edge>().First(e => e.IsSame(aKey));
            if (anEdge.IsDegenerate)
            {
                continue;
            }

            double aStated = Kerf.Engine.Topology.Brep.Tool.Tolerance(anEdge);
            double aMeasured = aFaces.Max(f => EdgeAnalysis.MeasuredSameParameterDeviation(anEdge, f));
            Assert.True(aMeasured <= aStated * (1 + 1e-6),
                        string.Create(CultureInfo.InvariantCulture, $"{id} {variable}: an edge stated {aStated:G6} measured {aMeasured:G6}"));
            EdgeFigure aFigure = EdgeFigures.Of(anEdge, aFaces).Value;
            Assert.NotEqual(FigureBasis.AtLeast, aFigure.Distance.Basis);
            if (aMeasured / aStated > aTightest.Ratio)
            {
                aTightest = (aMeasured / aStated, aStated, aMeasured);
            }

            anAudited++;
        }

        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"{anAudited} edges within their tolerances, the tightest stated {aTightest.Stated:G6} for {aTightest.Measured:G6}"));
        Assert.True(anAudited > 0);
    }
}
