// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;
using System.Globalization;
using System.IO.Compression;
using System.Text;
using Kerf.Kernel.TestHarness;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// BOPAlgo_MakePeriodic and BOPAlgo_MakeConnected against native OCCT's, recorded once by tools/borec (connected area):
/// the corpus's periodicity and mkconnected command sequences, captured by Draw-lite, and random sequences on
/// primitives, replayed as BOPTest's commands run them.
/// </summary>
/// <remarks>
/// After each step the recording holds native's dump (tools/borec/connected.cpp): the alerts, the result's BRep text,
/// the history, and the twins (sorted indices) or the materials and origins of every result sub-shape. The port
/// replays the same steps on the shapes read from the same text (frozen, as BRepTools.Read publishes them) and writes
/// the same dump. Two ways: unpublished (the steps read the algorithms' unfrozen results, as native's do) and
/// published (each step's result is published first, as Draw-lite's commands do). Results are compared as bytes, then
/// with the Free flag masked, then canonically.
/// </remarks>
public class BOPAlgo_ConnectedNativeTests(ITestOutputHelper output)
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // published, random/periodic-43 step 2 (repeatshape r -z 1): result different (canonically different:
        // TopAbs_VERTEX vertex (-0.470146430299807 0.916245208129656 0.38897896791718): native tol=1.18565101457671E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.24492109919369E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_VERTEX vertex (-0.590761447888206 -0.469158602152647 0.388978967917181): native
        // tol=1.18565100786795E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.24492109919369E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [3.12285298173858, 6.128240375802]: native
        // tol=1.1856510070829E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.24492109919369E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0
        // infinite=0), history sets (multiplicity), extra identical
        ["E35C2159189605AF"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): published, random/periodic-43 step 2 (repeatshape r -z 1): result different",
        // published, random/periodic-53 step 1 (makeperiodic r s1 -z 1.058200535505835 -trim -0.45521853808511181): result
        // different (canonically different: TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723):
        // native tol=1.22049961345841E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native
        // tol=1.22049961345841E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.2815117747431E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0
        // infinite=0), history identical, extra identical
        ["45F60D845151364E"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): published, random/periodic-53 step 1 (makeperiodic r s1 -z 1.058200535505835 -trim -0.45521853808511181): result different",
        // published, random/periodic-53 step 2 (repeatshape r -z 1): result different (canonically different:
        // TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723): native tol=1.22049961345841E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 1.661182532926563): native
        // tol=1.22049961345841E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native
        // tol=1.22049961345841E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.2815117747431E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0
        // TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native tol=1.22049961345841E-07 degenerated=0
        // sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0; port tol=1.2815117747431E-07
        // degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0), history sets, extra
        // identical
        ["BC1A176822903373"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): published, random/periodic-53 step 2 (repeatshape r -z 1): result different",
        // published, random/periodic-53 step 3 (clearrepetitions r): result different (canonically different:
        // TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723): native tol=1.22049961345841E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native tol=1.22049961345841E-07 degenerated=0
        // sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0; port tol=1.2815117747431E-07
        // degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0), history identical, extra
        // identical
        ["3E02E5DD75163D38"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): published, random/periodic-53 step 3 (clearrepetitions r): result different",
        // published, random/periodic-53 step 4 (repeatshape r -z -2): result different (canonically different:
        // TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723): native tol=1.22049961345841E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 -0.455218538085112): native
        // tol=1.22049961651152E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.28151177779621E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 -1.51341907359095):
        // native tol=1.22049961817686E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.28151177946155E-07
        // closed=1 orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native
        // tol=1.22049961345841E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.2815117747431E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0
        // TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native tol=1.22049961595641E-07 degenerated=0
        // sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0; port tol=1.2815117772411E-07
        // degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0 TopAbs_EDGE edge Geom_Circle
        // [0, 6.28318530717959]: native tol=1.22049961595641E-07 degenerated=0 sameparameter=1 samerange=1 closed=0
        // orientable=1 convex=0 infinite=0; port tol=1.2815117772411E-07 degenerated=0 sameparameter=1 samerange=1
        // closed=0 orientable=1 convex=0 infinite=0), history sets, extra identical
        ["EFC0E0A9BEDAED63"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): published, random/periodic-53 step 4 (repeatshape r -z -2): result different",
        // unpublished, random/periodic-43 step 2 (repeatshape r -z 1): result different (canonically different:
        // TopAbs_VERTEX vertex (-0.470146430299807 0.916245208129656 0.38897896791718): native tol=1.18565101457671E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.24492109919369E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_VERTEX vertex (-0.590761447888206 -0.469158602152647 0.388978967917181): native
        // tol=1.18565100786795E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.24492109919369E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [3.12285298173858, 6.128240375802]: native
        // tol=1.1856510070829E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.24492109919369E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0
        // infinite=0), history sets, extra identical
        ["9E0221CD54D16038"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): unpublished, random/periodic-43 step 2 (repeatshape r -z 1): result different",
        // unpublished, random/periodic-53 step 1 (makeperiodic r s1 -z 1.058200535505835 -trim -0.45521853808511181):
        // result different (canonically different: TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859
        // 0.602981997420723): native tol=1.22049961345841E-07 closed=1 orientable=1 convex=1 infinite=0; port
        // tol=1.2815117747431E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [0,
        // 6.28318530717959]: native tol=1.22049961345841E-07 degenerated=0 sameparameter=1 samerange=1 closed=0
        // orientable=1 convex=0 infinite=0; port tol=1.2815117747431E-07 degenerated=0 sameparameter=1 samerange=1
        // closed=0 orientable=1 convex=0 infinite=0), history identical, extra identical
        ["B57DFFB732DF2AEB"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): unpublished, random/periodic-53 step 1 (makeperiodic r s1 -z 1.058200535505835 -trim -0.45521853808511181): result different",
        // unpublished, random/periodic-53 step 2 (repeatshape r -z 1): result different (canonically different:
        // TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723): native tol=1.22049961345841E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 1.661182532926563): native
        // tol=1.22049961345841E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native
        // tol=1.22049961345841E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.2815117747431E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0
        // TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native tol=1.22049961345841E-07 degenerated=0
        // sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0; port tol=1.2815117747431E-07
        // degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0), history sets, extra
        // identical
        ["A135C1A7926C3560"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): unpublished, random/periodic-53 step 2 (repeatshape r -z 1): result different",
        // unpublished, random/periodic-53 step 3 (clearrepetitions r): result different (canonically different:
        // TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723): native tol=1.22049961345841E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native tol=1.22049961345841E-07 degenerated=0
        // sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0; port tol=1.2815117747431E-07
        // degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0), history identical, extra
        // identical
        ["B7E5F4212216BB9F"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): unpublished, random/periodic-53 step 3 (clearrepetitions r): result different",
        // unpublished, random/periodic-53 step 4 (repeatshape r -z -2): result different (canonically different:
        // TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 0.602981997420723): native tol=1.22049961345841E-07
        // closed=1 orientable=1 convex=1 infinite=0; port tol=1.2815117747431E-07 closed=1 orientable=1 convex=1
        // infinite=0 TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 -0.455218538085112): native
        // tol=1.22049961651152E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.28151177779621E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (0.132785101644695 -0.157783097959859 -1.51341907359095):
        // native tol=1.22049961817686E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.28151177946155E-07
        // closed=1 orientable=1 convex=1 infinite=0 TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native
        // tol=1.22049961345841E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0;
        // port tol=1.2815117747431E-07 degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0
        // TopAbs_EDGE edge Geom_Circle [0, 6.28318530717959]: native tol=1.22049961595641E-07 degenerated=0
        // sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0; port tol=1.2815117772411E-07
        // degenerated=0 sameparameter=1 samerange=1 closed=0 orientable=1 convex=0 infinite=0 TopAbs_EDGE edge Geom_Circle
        // [0, 6.28318530717959]: native tol=1.22049961595641E-07 degenerated=0 sameparameter=1 samerange=1 closed=0
        // orientable=1 convex=0 infinite=0; port tol=1.2815117772411E-07 degenerated=0 sameparameter=1 samerange=1
        // closed=0 orientable=1 convex=0 infinite=0), history sets, extra identical
        ["95F6B3EBF326752D"] = "lane SPM's honest SameParameter (fix/same-parameter-honest): an edge's tolerance covers its curve on a face's distance measured on every knot span, where OCCT stated even samples (with OCCT's figures put back the step replays as recorded): unpublished, random/periodic-53 step 4 (repeatshape r -z -2): result different",
        // published, random/periodic-37 step 1 (makeperiodic r s1 -y 1.7438626723238608 -trim -1.4480356997581509): result
        // different (canonically different: TopAbs_VERTEX vertex (-0.480857825359537 0.29582697256571 1.10587300550595):
        // native tol=1.50000004014113E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.480857825359537 -1.44803569975815 1.10587300550595):
        // native tol=1.50000004014113E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1
        // orientable=1 convex=1 infinite=0), history sets, extra identical
        ["8FC5BE650C734E19"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-37 step 1 (makeperiodic r s1 -y 1.7438626723238608 -trim -1.4480356997581509): result different (canonically different:",
        // published, random/periodic-37 step 2 (repeatshape r -y 2): result different (canonically different: TopAbs_VERTEX
        // vertex (-0.480857825359537 0.29582697256571 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 2.03968964488957 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 3.78355231721343 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -1.44803569975815 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0), history sets
        // (multiplicity), extra identical
        ["99E88A03C0017FEA"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-37 step 2 (repeatshape r -y 2): result different (canonically different:",
        // published, random/periodic-37 step 3 (clearrepetitions r): result different (canonically different: TopAbs_VERTEX
        // vertex (-0.480857825359537 0.29582697256571 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -1.44803569975815 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0), history sets, extra
        // identical
        ["99A48AA194FFBC56"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-37 step 3 (clearrepetitions r): result different (canonically different:",
        // published, random/periodic-37 step 4 (repeatshape r -y -2): result different (canonically different: TopAbs_VERTEX
        // vertex (-0.480857825359537 0.29582697256571 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -1.44803569975815 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -3.19189837208201 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -4.93576104440587 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0), history sets, extra
        // identical
        ["6E720466B053D17A"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-37 step 4 (repeatshape r -y -2): result different (canonically different:",
        // published, random/periodic-46 step 1 (makeperiodic r s1 -x 2.0769922111481653 -y 0.70153228448469296 -trim
        // -1.1793937894101916): result different (canonically different: unmatched TopAbs_VERTEX vertex (0.116052498358242
        // -0.477861504925499 -1.11378906932061) [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port
        // unmatched TopAbs_VERTEX vertex (0.116052498358242 -1.17939378941019 -1.11378906932061)
        // [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -0.477861504925499 -1.11378906932062) [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -1.17939378941019 -1.11378906932062)
        // [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.301283992804926, 1.68609400196177] [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Line [0.301283992804916, 1.68609400196177] [3C019A77DC4E386C193CAAE01BF92F7C]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [7.54909999090299, 7.57259739799359] [5B50E0AF10F78A0B293D40108FFC2961]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177] [61E5C2EBE3395AF24C567D89850D91F9]:
        // 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804916]
        // [66C1BA6D140372B0DF763A3E9571CA26]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926,
        // 1.68609400196177] [6BB3A3630A1BA6A2C7258D48B142BB10]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [5.01727062345618, 7.54909999090301] [6D27EC8C053CC9DD4B5D3F29F5DB7BC5]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [5.01727062345618, 7.54909999090299] [7B9C4D8AE5DBACA58FB3E400E8F3D3DC]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804926] [896FE3D7E45CA1457743E586F7D9A7B6]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301, 7.57259739799359]
        // [92416398B2F31D32D42EFAA08EF49F34]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301,
        // 7.57259739799359] [A563A69570FC306E17381D1F84B852F4]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [7.54909999090299, 7.57259739799359] [BE19FF88C2A1A829BBBE7BD7A5B58BA3]: 1 native, 0 port unmatched TopAbs_WIRE
        // TopAbs_WIRE of 5 children [1D43C101763C7E76D2C9138724E25D45]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of
        // 5 children [295A501859C111482770A8A659CA4C53]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [32F9132E8A7B17893C5FE2BE2DCBAF68]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [57279E20262510454F6328669036E3FB]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["9E4EE22FAA713D1F"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-46 step 1 (makeperiodic r s1 -x 2.0769922111481653 -y 0.70153228448469296 -trim -1.1793937894101916): result different (can",
        // published, random/periodic-46 step 2 (repeatshape r -x 1 -y -1): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.116052498358242 -0.477861504925499 -1.11378906932061)
        // [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358242 -1.17939378941019 -1.11378906932061) [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.116052498358242 -1.880926073894883 -1.11378906932061)
        // [V3FBDB59DD511579CBFFE1845F05927BDBFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -0.477861504925499 -1.11378906932062) [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -1.17939378941019 -1.11378906932062)
        // [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -1.880926073894883 -1.11378906932062) [V3FBDB59DD5115D86BFFE1845F05927BDBFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (2.19304470950641 -1.17939378941019 -1.11378906932061)
        // [V40018B5B064FF781BFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (2.193044709506412 -0.477861504925499 -1.11378906932061) [V40018B5B064FF785BFDE95486BEB07F7BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (2.193044709506412 -1.880926073894883 -1.11378906932061)
        // [V40018B5B064FF785BFFE1845F05927BDBFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (2.19304470950643 -1.17939378941019 -1.11378906932062) [V40018B5B064FF7AEBFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (2.1930447095064327 -0.477861504925499 -1.11378906932062)
        // [V40018B5B064FF7B4BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (2.1930447095064327 -1.880926073894883 -1.11378906932062) [V40018B5B064FF7B4BFFE1845F05927BDBFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177]
        // [0E0D3D55C064E6CC5F26EEF8930235FE]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926,
        // 1.68609400196177] [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.291841635459976, 0.301283992804926] [1DF5537EA1A327B5E0D40936FF80D3E9]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Line [0.301283992804916, 1.68609400196177] [218F07635DAAEEB0DDE6BB68924A0DB5]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804916] [3086D5965DCA8264293A417C1301BDB5]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177] [3C019A77DC4E386C193CAAE01BF92F7C]:
        // 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177]
        // [50EB726F15642F2C7118522C034BC397]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926,
        // 1.68609400196177] [5658A75AA36AE077FC539C8899675C21]: 1 native, 0 port ... 138 more unmatched), history sets
        // (multiplicity), extra identical
        ["5A277389307AC594"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-46 step 2 (repeatshape r -x 1 -y -1): result different (canonically different:",
        // published, random/periodic-46 step 3 (clearrepetitions r): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.116052498358242 -0.477861504925499 -1.11378906932061)
        // [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358242 -1.17939378941019 -1.11378906932061) [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -0.477861504925499 -1.11378906932062)
        // [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -1.17939378941019 -1.11378906932062) [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177]
        // [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916,
        // 1.68609400196177] [3C019A77DC4E386C193CAAE01BF92F7C]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [7.54909999090299, 7.57259739799359] [5B50E0AF10F78A0B293D40108FFC2961]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [0.301283992804916, 1.68609400196177] [61E5C2EBE3395AF24C567D89850D91F9]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804916] [66C1BA6D140372B0DF763A3E9571CA26]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177] [6BB3A3630A1BA6A2C7258D48B142BB10]:
        // 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.01727062345618, 7.54909999090301]
        // [6D27EC8C053CC9DD4B5D3F29F5DB7BC5]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.01727062345618,
        // 7.54909999090299] [7B9C4D8AE5DBACA58FB3E400E8F3D3DC]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.291841635459976, 0.301283992804926] [896FE3D7E45CA1457743E586F7D9A7B6]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [7.54909999090301, 7.57259739799359] [92416398B2F31D32D42EFAA08EF49F34]: 0 native, 1 port
        // unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301, 7.57259739799359] [A563A69570FC306E17381D1F84B852F4]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090299, 7.57259739799359]
        // [BE19FF88C2A1A829BBBE7BD7A5B58BA3]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 5 children
        // [1D43C101763C7E76D2C9138724E25D45]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 5 children
        // [295A501859C111482770A8A659CA4C53]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [32F9132E8A7B17893C5FE2BE2DCBAF68]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [57279E20262510454F6328669036E3FB]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["76CCDDB690B2D0F8"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-46 step 3 (clearrepetitions r): result different (canonically different:",
        // published, random/periodic-46 step 4 (repeatshape r -x -2): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.116052498358242 -0.477861504925499 -1.11378906932061)
        // [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358242 -1.17939378941019 -1.11378906932061) [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -0.477861504925499 -1.11378906932062)
        // [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -1.17939378941019 -1.11378906932062) [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-1.9609397127899069 -0.477861504925499 -1.11378906932062)
        // [VBFFF600251FDC3B8BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-1.9609397127899069 -1.17939378941019 -1.11378906932062) [VBFFF600251FDC3B8BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-1.9609397127899277 -0.477861504925499 -1.11378906932061)
        // [VBFFF600251FDC416BFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-1.9609397127899277 -1.17939378941019 -1.11378906932061) [VBFFF600251FDC416BFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-4.037931923938067 -0.477861504925499 -1.11378906932062)
        // [VC01026D7A0532747BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-4.037931923938067 -1.17939378941019 -1.11378906932062) [VC01026D7A0532747BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-4.037931923938088 -0.477861504925499 -1.11378906932061)
        // [VC01026D7A053275FBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-4.037931923938088 -1.17939378941019 -1.11378906932061) [VC01026D7A053275FBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090299, 7.57259739799359]
        // [0DC872CD47A27B9F48AB8566984E369B]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916,
        // 1.68609400196177] [0E7A5A411BBA9FCF2A0CF7A5D367C918]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.301283992804926, 1.68609400196177] [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Line [0.301283992804926, 1.68609400196177] [12CD448EC5ABEEDBE4BB23E163EED09B]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [5.01727062345618, 7.54909999090301] [16FF7CED97C5D60774C1B69F24C467CF]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177] [23AD728DCF8CC96F7C7EC3E7BED33834]:
        // 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177]
        // [3C019A77DC4E386C193CAAE01BF92F7C]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301,
        // 7.57259739799359] [3CC50C950FEEB4738AE1CA551F81D1B6]: 0 native, 1 port ... 114 more unmatched), history sets, extra
        // identical
        ["8BD010AC73AE264B"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-46 step 4 (repeatshape r -x -2): result different (canonically different:",
        // published, random/periodic-47 step 1 (makeperiodic r s1 -x 2.1574353487412954 -y 2.8852143280434608 -z
        // 1.4367525113198707 -trim -1.4808198239940626): result different (canonically different: unmatched TopAbs_VERTEX
        // vertex (-0.196838349123612 -0.784907939714606 -0.0440673126741919)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -1.48081982399406) [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -0.0440673126741919)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -1.48081982399406) [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [189D45B41419AEECE4CA0B20FFC86478]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [4.52118204120898,
        // 8.04518857315022] [2F0806D11E86D79C7BBC475664159917]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [38D8096A84C226206A65EB23F34F3745]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [-0.450442038772223, -0.03640875865596] [4AF3259574611796DE5BA03E6067175A]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299] [4BBA622AC618E6792C922DEF69F47C39]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299]
        // [5218F1DAFAF5C18F98BF67B4087E97AC]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-0.450442038772223,
        // -0.03640875865596] [5B4723C7617E8DB92EFD70FB1D582747]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [6E553600941A26E8C854E840AA043222]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [4.52118204120898, 8.04518857315022] [925F23A2408A91F8C3BE78A10CA1AB6B]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223] [D1BA0B2C35452C2DCB7B466788E75150]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [D74605B11A9F47E4B88E5B09C8A9CBC1]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496,
        // -0.450442038772223] [D8F5403BC4EBCB50201AD8690CEF38F4]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 2
        // children [421D6CFCA7F4DDC7E4EDC940AFB3EA36]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4C87848640EB256C94F3A8E8E57F4E6D]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4E00157D0192A2D5015B653492BD51C0]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 10 children
        // [5297F7860375C53985EF4A20AEFAE6C0]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["8D0039DB0363401E"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-47 step 1 (makeperiodic r s1 -x 2.1574353487412954 -y 2.8852143280434608 -z 1.4367525113198707 -trim -1.4808198239940626): ",
        // published, random/periodic-47 step 2 (repeatshape r -x 1 -y -1 -z 1): result different (canonically different:
        // unmatched TopAbs_VERTEX vertex (1.96059699961768 -0.784907939714605 -0.0440673126741919)
        // [V3FFF5E9AF59FE608BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (1.96059699961768 -0.784907939714606 -0.0440673126741919) [V3FFF5E9AF59FE608BFE91DF7416E3D37BFA68FFDA5843AB9]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (1.9605969996176869 -0.784907939714605 1.392685198645678)
        // [V3FFF5E9AF59FE627BFE91DF7416E3D2E3FF64870465CE739]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176869 -0.784907939714605 -1.48081982399406) [V3FFF5E9AF59FE627BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (1.9605969996176869 -3.6701222677580647 1.392685198645678)
        // [V3FFF5E9AF59FE627C00D5C691042BCEA3FF64870465CE739]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176869 -3.6701222677580647 -1.48081982399406) [V3FFF5E9AF59FE627C00D5C691042BCEABFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (1.9605969996176877 -0.784907939714606 1.392685198645678)
        // [V3FFF5E9AF59FE62BBFE91DF7416E3D373FF64870465CE739]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176877 -0.784907939714606 -1.48081982399406) [V3FFF5E9AF59FE62BBFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (1.9605969996176877 -3.670122267758066 1.392685198645678)
        // [V3FFF5E9AF59FE62BC00D5C691042BCED3FF64870465CE739]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176877 -3.670122267758066 -1.48081982399406) [V3FFF5E9AF59FE62BC00D5C691042BCEDBFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 1.392685198645678)
        // [VBFC931FFC00AD255BFE91DF7416E3D373FF64870465CE739]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -0.0440673126741919) [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 -1.48081982399406)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -3.670122267758066 1.392685198645678) [VBFC931FFC00AD255C00D5C691042BCED3FF64870465CE739]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123612 -3.670122267758066 -1.48081982399406)
        // [VBFC931FFC00AD255C00D5C691042BCEDBFF7B17020B52ADC]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -3.67012226775807 -0.0440673126741919) [VBFC931FFC00AD255C00D5C691042BCF6BFA68FFDA5843AB9]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 1.392685198645678)
        // [VBFC931FFC00AD279BFE91DF7416E3D2E3FF64870465CE739]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -0.0440673126741919) [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -1.48081982399406)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -3.6701222677580647 1.392685198645678) [VBFC931FFC00AD279C00D5C691042BCEA3FF64870465CE739]: 0
        // native, 1 port ... 264 more unmatched TopAbs_VERTEX vertex (1.96059699961768 -3.67012226775807 -0.0440673126741919):
        // native tol=1.50000006928061E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.50000005730837E-07 closed=1
        // orientable=1 convex=1 infinite=0), history sets (multiplicity), extra identical
        ["EB41DBC406A71834"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-47 step 2 (repeatshape r -x 1 -y -1 -z 1): result different (canonically different:",
        // published, random/periodic-47 step 3 (clearrepetitions r): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 -0.0440673126741919)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -1.48081982399406) [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -0.0440673126741919)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -1.48081982399406) [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [189D45B41419AEECE4CA0B20FFC86478]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [4.52118204120898,
        // 8.04518857315022] [2F0806D11E86D79C7BBC475664159917]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [38D8096A84C226206A65EB23F34F3745]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [-0.450442038772223, -0.03640875865596] [4AF3259574611796DE5BA03E6067175A]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299] [4BBA622AC618E6792C922DEF69F47C39]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299]
        // [5218F1DAFAF5C18F98BF67B4087E97AC]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-0.450442038772223,
        // -0.03640875865596] [5B4723C7617E8DB92EFD70FB1D582747]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [6E553600941A26E8C854E840AA043222]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [4.52118204120898, 8.04518857315022] [925F23A2408A91F8C3BE78A10CA1AB6B]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223] [D1BA0B2C35452C2DCB7B466788E75150]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [D74605B11A9F47E4B88E5B09C8A9CBC1]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496,
        // -0.450442038772223] [D8F5403BC4EBCB50201AD8690CEF38F4]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 2
        // children [421D6CFCA7F4DDC7E4EDC940AFB3EA36]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4C87848640EB256C94F3A8E8E57F4E6D]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4E00157D0192A2D5015B653492BD51C0]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 10 children
        // [5297F7860375C53985EF4A20AEFAE6C0]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["173089D5ACE326B2"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-47 step 3 (clearrepetitions r): result different (canonically different:",
        // published, random/periodic-47 step 4 (repeatshape r -x -2): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 -0.0440673126741919)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -1.48081982399406) [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -0.0440673126741919)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -1.48081982399406) [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-2.3542736978649117 -0.784907939714606 -0.0440673126741919)
        // [VC002D58D72D14D60BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-2.3542736978649117 -0.784907939714606 -1.48081982399406) [VC002D58D72D14D60BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-2.354273697864913 -0.784907939714605 -0.0440673126741919)
        // [VC002D58D72D14D63BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-2.354273697864913 -0.784907939714605 -1.48081982399406) [VC002D58D72D14D63BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-4.511709046606202 -0.784907939714606 -0.0440673126741919)
        // [VC0120BFD74D0F6C3BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-4.511709046606202 -0.784907939714606 -1.48081982399406) [VC0120BFD74D0F6C3BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-4.511709046606203 -0.784907939714605 -0.0440673126741919)
        // [VC0120BFD74D0F6C4BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-4.511709046606203 -0.784907939714605 -1.48081982399406) [VC0120BFD74D0F6C4BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [012A54B7B8B8D6292F92C9DE04408660]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [-0.450442038772223,
        // -0.03640875865596] [16214633E6CE5919AE31E30E6E10D440]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [17C5F05CA8BD33D60C20DFE4AF8904CF]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Line [-1.70202233639496, -0.450442038772223] [189D45B41419AEECE4CA0B20FFC86478]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223] [18FF0D115A35DC36B695716521694142]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [4.52118204120898, 8.04518857315022]
        // [2F0806D11E86D79C7BBC475664159917]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [8.04518857315022,
        // 10.4635951632299] [38D8096A84C226206A65EB23F34F3745]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [-0.450442038772223, -0.03640875865596] [4235C4A20F66B3C2DB706A03646F34E0]: 0 native, 1 port ... 114 more
        // unmatched), history sets, extra identical
        ["99EFC34631B4EDFA"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-47 step 4 (repeatshape r -x -2): result different (canonically different:",
        // published, random/periodic-6 step 1 (makeperiodic r s1 -z 0.99850065995363069 -trim -0.69580704561040263): result
        // different (canonically different: unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853
        // 0.302693614343228) [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX
        // vertex (0.0581366862726715 -0.409408124916853 -0.695807045610403)
        // [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 0.302693614343228) [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 -0.695807045610403)
        // [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 0.302693614343228) [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 -0.695807045610403)
        // [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 0.302693614343228) [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 -0.695807045610403)
        // [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line
        // [-1.04719879017288, -0.752477680475343] [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [5.90838386278173, 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port
        // unmatched TopAbs_EDGE edge Geom_Line [-0.752477680475343, -0.292971408131013] [318B74B5EB70FDC0CA75C808C08CF078]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [2.40369853795933, 3.8794867692202]
        // [3C4F60BEF47AD88D2FC4795DD87D0308]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [4521EB04135EE383C064AC90A6955993]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line
        // [-0.752477680475343, -0.292971408131013] [616CDCA9AD214B18F84279E66E350427]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [6.65798675157742, 7.02107942280996] [6E7D611BA5E5B996FEEB0317B465BE28]: 0 native, 1 port
        // unmatched TopAbs_EDGE edge Geom_Ellipse [6.65798675157742, 7.02107942280996] [7CC46F4AD24383C6B2D17CC4DFB3DC45]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [8412F33984B3A5D7ADF4E5D90810B318]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [2.40369853795933,
        // 3.8794867692202] [87A765434623F40D61144718A4020475]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [6.65798675157742, 7.02107942280996] [8F251E92EF7C2299CA77C7037737FC8C]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [2.40369853795933, 3.8794867692202] [99379B4E512E6EDC0DC72D18DA239839]: 1 native, 0 port ... 42 more
        // unmatched), history sets, extra identical
        ["9DC7D02617199EDF"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-6 step 1 (makeperiodic r s1 -z 0.99850065995363069 -trim -0.69580704561040263): result different (canonically different:",
        // published, random/periodic-6 step 2 (repeatshape r -z 1): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 1.301194274296859) [V3FADC4177C7A55DABFDA33BE22CF03233FF4D1B1165D8F35]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 -0.695807045610403)
        // [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 0.302693614343228) [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 1.301194274296859)
        // [V3FADC4177C7A55DABFDA33BE22CF03353FF4D1B1165D8F35]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 1.301194274296859) [VBFBF93C840FAE22EBFE7B9D018720DCB3FF4D1B1165D8F35]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 -0.695807045610403)
        // [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 0.302693614343228) [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 1.301194274296859)
        // [VBFBF93C840FAE276BFE7B9D018720DCB3FF4D1B1165D8F35]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [2.15219514107284, 2.40369853795933] [1CDA2FD3179C2F8753FB5E40E70EBD5A]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [-0.752477680475343, -0.292971408131013] [318B74B5EB70FDC0CA75C808C08CF078]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [2.40369853795933, 3.8794867692202] [3C4F60BEF47AD88D2FC4795DD87D0308]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [7.02107942280996, 8.00501630656969]
        // [42BD52E399648FE1EB029C6BB125D4BF]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [4521EB04135EE383C064AC90A6955993]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [7.02107942280996, 8.00501630656969] [552BE2086078109B6708A8FB9CD55FAA]: 0 native, 1 port ... 88 more unmatched),
        // history sets (multiplicity), extra identical
        ["F3C261D4DBCCB68F"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-6 step 2 (repeatshape r -z 1): result different (canonically different:",
        // published, random/periodic-6 step 3 (clearrepetitions r): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [-0.752477680475343, -0.292971408131013] [318B74B5EB70FDC0CA75C808C08CF078]: 0 native, 1 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [2.40369853795933, 3.8794867692202] [3C4F60BEF47AD88D2FC4795DD87D0308]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [5.90838386278173, 6.65798675157742] [4521EB04135EE383C064AC90A6955993]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [-0.752477680475343, -0.292971408131013]
        // [616CDCA9AD214B18F84279E66E350427]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [6.65798675157742,
        // 7.02107942280996] [6E7D611BA5E5B996FEEB0317B465BE28]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [6.65798675157742, 7.02107942280996] [7CC46F4AD24383C6B2D17CC4DFB3DC45]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Line [-1.04719879017288, -0.752477680475343] [8412F33984B3A5D7ADF4E5D90810B318]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [2.40369853795933, 3.8794867692202] [87A765434623F40D61144718A4020475]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [6.65798675157742, 7.02107942280996]
        // [8F251E92EF7C2299CA77C7037737FC8C]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [2.40369853795933,
        // 3.8794867692202] [99379B4E512E6EDC0DC72D18DA239839]: 1 native, 0 port ... 42 more unmatched), history sets, extra
        // identical
        ["3A27EBBC28D69127"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-6 step 3 (clearrepetitions r): result different (canonically different:",
        // published, random/periodic-6 step 4 (repeatshape r -z -2): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 -1.69430770556403)
        // [V3FADC4177C7A55DABFDA33BE22CF0323BFFB1BE2658C2206]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 -2.692808365517663) [V3FADC4177C7A55DABFDA33BE22CF0323C0058ADF1CC2593F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 -1.69430770556403)
        // [V3FADC4177C7A55DABFDA33BE22CF0335BFFB1BE2658C2206]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -2.692808365517663) [V3FADC4177C7A55DABFDA33BE22CF0335C0058ADF1CC2593F]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 -1.69430770556403)
        // [VBFBF93C840FAE22EBFE7B9D018720DCBBFFB1BE2658C2206]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 -2.692808365517663) [VBFBF93C840FAE22EBFE7B9D018720DCBC0058ADF1CC2593F]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 -1.69430770556403)
        // [VBFBF93C840FAE276BFE7B9D018720DCBBFFB1BE2658C2206]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -2.692808365517663) [VBFBF93C840FAE276BFE7B9D018720DCBC0058ADF1CC2593F]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [1254230945C4EDA8F9F36C39859B96C1]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [2.15219514107284, 2.40369853795933] [138DA7755030C6D8F5907939BBB9E8D2]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [5.90838386278173, 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port ... 134 more
        // unmatched), history sets, extra identical
        ["F2D500ADCE4FA2C9"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): published, random/periodic-6 step 4 (repeatshape r -z -2): result different (canonically different:",
        // unpublished, random/periodic-37 step 1 (makeperiodic r s1 -y 1.7438626723238608 -trim -1.4480356997581509): result
        // different (canonically different: TopAbs_VERTEX vertex (-0.480857825359537 0.29582697256571 1.10587300550595):
        // native tol=1.50000004014113E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1
        // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.480857825359537 -1.44803569975815 1.10587300550595):
        // native tol=1.50000004014113E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1
        // orientable=1 convex=1 infinite=0), history sets, extra identical
        ["6F18FAA307503D62"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-37 step 1 (makeperiodic r s1 -y 1.7438626723238608 -trim -1.4480356997581509): result different (canonically different:",
        // unpublished, random/periodic-37 step 2 (repeatshape r -y 2): result different (canonically different: TopAbs_VERTEX
        // vertex (-0.480857825359537 0.29582697256571 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 2.03968964488957 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 3.78355231721343 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -1.44803569975815 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0), history sets, extra
        // identical
        ["C29DE15A58DFB7A8"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-37 step 2 (repeatshape r -y 2): result different (canonically different:",
        // unpublished, random/periodic-37 step 3 (clearrepetitions r): result different (canonically different: TopAbs_VERTEX
        // vertex (-0.480857825359537 0.29582697256571 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -1.44803569975815 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0), history sets, extra
        // identical
        ["9C4FD6F3CB7DC5EA"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-37 step 3 (clearrepetitions r): result different (canonically different:",
        // unpublished, random/periodic-37 step 4 (repeatshape r -y -2): result different (canonically different: TopAbs_VERTEX
        // vertex (-0.480857825359537 0.29582697256571 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -1.44803569975815 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -3.19189837208201 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
        // (-0.480857825359537 -4.93576104440587 1.10587300550595): native tol=1.50000004014113E-07 closed=1 orientable=1
        // convex=1 infinite=0; port tol=1.50000003367931E-07 closed=1 orientable=1 convex=1 infinite=0), history sets, extra
        // identical
        ["E3FF107760008993"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-37 step 4 (repeatshape r -y -2): result different (canonically different:",
        // unpublished, random/periodic-46 step 1 (makeperiodic r s1 -x 2.0769922111481653 -y 0.70153228448469296 -trim
        // -1.1793937894101916): result different (canonically different: unmatched TopAbs_VERTEX vertex (0.116052498358242
        // -0.477861504925499 -1.11378906932061) [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port
        // unmatched TopAbs_VERTEX vertex (0.116052498358242 -1.17939378941019 -1.11378906932061)
        // [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -0.477861504925499 -1.11378906932062) [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -1.17939378941019 -1.11378906932062)
        // [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.301283992804926, 1.68609400196177] [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Line [0.301283992804916, 1.68609400196177] [3C019A77DC4E386C193CAAE01BF92F7C]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [7.54909999090299, 7.57259739799359] [5B50E0AF10F78A0B293D40108FFC2961]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177] [61E5C2EBE3395AF24C567D89850D91F9]:
        // 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804916]
        // [66C1BA6D140372B0DF763A3E9571CA26]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926,
        // 1.68609400196177] [6BB3A3630A1BA6A2C7258D48B142BB10]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [5.01727062345618, 7.54909999090301] [6D27EC8C053CC9DD4B5D3F29F5DB7BC5]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [5.01727062345618, 7.54909999090299] [7B9C4D8AE5DBACA58FB3E400E8F3D3DC]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804926] [896FE3D7E45CA1457743E586F7D9A7B6]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301, 7.57259739799359]
        // [92416398B2F31D32D42EFAA08EF49F34]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301,
        // 7.57259739799359] [A563A69570FC306E17381D1F84B852F4]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [7.54909999090299, 7.57259739799359] [BE19FF88C2A1A829BBBE7BD7A5B58BA3]: 1 native, 0 port unmatched TopAbs_WIRE
        // TopAbs_WIRE of 5 children [1D43C101763C7E76D2C9138724E25D45]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of
        // 5 children [295A501859C111482770A8A659CA4C53]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [32F9132E8A7B17893C5FE2BE2DCBAF68]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [57279E20262510454F6328669036E3FB]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["69AA14D91E386DD7"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-46 step 1 (makeperiodic r s1 -x 2.0769922111481653 -y 0.70153228448469296 -trim -1.1793937894101916): result different (c",
        // unpublished, random/periodic-46 step 2 (repeatshape r -x 1 -y -1): result different (canonically different:
        // unmatched TopAbs_VERTEX vertex (0.116052498358242 -0.477861504925499 -1.11378906932061)
        // [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358242 -1.17939378941019 -1.11378906932061) [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.116052498358242 -1.880926073894883 -1.11378906932061)
        // [V3FBDB59DD511579CBFFE1845F05927BDBFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -0.477861504925499 -1.11378906932062) [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -1.17939378941019 -1.11378906932062)
        // [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -1.880926073894883 -1.11378906932062) [V3FBDB59DD5115D86BFFE1845F05927BDBFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (2.19304470950641 -1.17939378941019 -1.11378906932061)
        // [V40018B5B064FF781BFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (2.193044709506412 -0.477861504925499 -1.11378906932061) [V40018B5B064FF785BFDE95486BEB07F7BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (2.193044709506412 -1.880926073894883 -1.11378906932061)
        // [V40018B5B064FF785BFFE1845F05927BDBFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (2.19304470950643 -1.17939378941019 -1.11378906932062) [V40018B5B064FF7AEBFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (2.1930447095064327 -0.477861504925499 -1.11378906932062)
        // [V40018B5B064FF7B4BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (2.1930447095064327 -1.880926073894883 -1.11378906932062) [V40018B5B064FF7B4BFFE1845F05927BDBFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177]
        // [0E0D3D55C064E6CC5F26EEF8930235FE]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926,
        // 1.68609400196177] [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.291841635459976, 0.301283992804926] [1DF5537EA1A327B5E0D40936FF80D3E9]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Line [0.301283992804916, 1.68609400196177] [218F07635DAAEEB0DDE6BB68924A0DB5]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804916] [3086D5965DCA8264293A417C1301BDB5]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177] [3C019A77DC4E386C193CAAE01BF92F7C]:
        // 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177]
        // [50EB726F15642F2C7118522C034BC397]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926,
        // 1.68609400196177] [5658A75AA36AE077FC539C8899675C21]: 1 native, 0 port ... 138 more unmatched), history sets, extra
        // identical
        ["962B66D79D67DF6E"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-46 step 2 (repeatshape r -x 1 -y -1): result different (canonically different:",
        // unpublished, random/periodic-46 step 3 (clearrepetitions r): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.116052498358242 -0.477861504925499 -1.11378906932061)
        // [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358242 -1.17939378941019 -1.11378906932061) [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -0.477861504925499 -1.11378906932062)
        // [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -1.17939378941019 -1.11378906932062) [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177]
        // [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916,
        // 1.68609400196177] [3C019A77DC4E386C193CAAE01BF92F7C]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [7.54909999090299, 7.57259739799359] [5B50E0AF10F78A0B293D40108FFC2961]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [0.301283992804916, 1.68609400196177] [61E5C2EBE3395AF24C567D89850D91F9]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [0.291841635459976, 0.301283992804916] [66C1BA6D140372B0DF763A3E9571CA26]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177] [6BB3A3630A1BA6A2C7258D48B142BB10]:
        // 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.01727062345618, 7.54909999090301]
        // [6D27EC8C053CC9DD4B5D3F29F5DB7BC5]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.01727062345618,
        // 7.54909999090299] [7B9C4D8AE5DBACA58FB3E400E8F3D3DC]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.291841635459976, 0.301283992804926] [896FE3D7E45CA1457743E586F7D9A7B6]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [7.54909999090301, 7.57259739799359] [92416398B2F31D32D42EFAA08EF49F34]: 0 native, 1 port
        // unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301, 7.57259739799359] [A563A69570FC306E17381D1F84B852F4]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090299, 7.57259739799359]
        // [BE19FF88C2A1A829BBBE7BD7A5B58BA3]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 5 children
        // [1D43C101763C7E76D2C9138724E25D45]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 5 children
        // [295A501859C111482770A8A659CA4C53]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [32F9132E8A7B17893C5FE2BE2DCBAF68]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [57279E20262510454F6328669036E3FB]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["537F138937C07272"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-46 step 3 (clearrepetitions r): result different (canonically different:",
        // unpublished, random/periodic-46 step 4 (repeatshape r -x -2): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.116052498358242 -0.477861504925499 -1.11378906932061)
        // [V3FBDB59DD511579CBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358242 -1.17939378941019 -1.11378906932061) [V3FBDB59DD511579CBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.116052498358263 -0.477861504925499 -1.11378906932062)
        // [V3FBDB59DD5115D86BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.116052498358263 -1.17939378941019 -1.11378906932062) [V3FBDB59DD5115D86BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-1.9609397127899069 -0.477861504925499 -1.11378906932062)
        // [VBFFF600251FDC3B8BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-1.9609397127899069 -1.17939378941019 -1.11378906932062) [VBFFF600251FDC3B8BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-1.9609397127899277 -0.477861504925499 -1.11378906932061)
        // [VBFFF600251FDC416BFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-1.9609397127899277 -1.17939378941019 -1.11378906932061) [VBFFF600251FDC416BFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-4.037931923938067 -0.477861504925499 -1.11378906932062)
        // [VC01026D7A0532747BFDE95486BEB07F7BFF1D2147CB5FD4C]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-4.037931923938067 -1.17939378941019 -1.11378906932062) [VC01026D7A0532747BFF2DECC05A9F4D9BFF1D2147CB5FD4C]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-4.037931923938088 -0.477861504925499 -1.11378906932061)
        // [VC01026D7A053275FBFDE95486BEB07F7BFF1D2147CB5FD1F]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-4.037931923938088 -1.17939378941019 -1.11378906932061) [VC01026D7A053275FBFF2DECC05A9F4D9BFF1D2147CB5FD1F]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090299, 7.57259739799359]
        // [0DC872CD47A27B9F48AB8566984E369B]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916,
        // 1.68609400196177] [0E7A5A411BBA9FCF2A0CF7A5D367C918]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line
        // [0.301283992804926, 1.68609400196177] [112530767451F58C401423FCB08044A8]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Line [0.301283992804926, 1.68609400196177] [12CD448EC5ABEEDBE4BB23E163EED09B]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [5.01727062345618, 7.54909999090301] [16FF7CED97C5D60774C1B69F24C467CF]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804926, 1.68609400196177] [23AD728DCF8CC96F7C7EC3E7BED33834]:
        // 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [0.301283992804916, 1.68609400196177]
        // [3C019A77DC4E386C193CAAE01BF92F7C]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [7.54909999090301,
        // 7.57259739799359] [3CC50C950FEEB4738AE1CA551F81D1B6]: 0 native, 1 port ... 114 more unmatched), history sets, extra
        // identical
        ["0A73232EF92DB767"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-46 step 4 (repeatshape r -x -2): result different (canonically different:",
        // unpublished, random/periodic-47 step 1 (makeperiodic r s1 -x 2.1574353487412954 -y 2.8852143280434608 -z
        // 1.4367525113198707 -trim -1.4808198239940626): result different (canonically different: unmatched TopAbs_VERTEX
        // vertex (-0.196838349123612 -0.784907939714606 -0.0440673126741919)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -1.48081982399406) [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -0.0440673126741919)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -1.48081982399406) [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [189D45B41419AEECE4CA0B20FFC86478]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [4.52118204120898,
        // 8.04518857315022] [2F0806D11E86D79C7BBC475664159917]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [38D8096A84C226206A65EB23F34F3745]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [-0.450442038772223, -0.03640875865596] [4AF3259574611796DE5BA03E6067175A]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299] [4BBA622AC618E6792C922DEF69F47C39]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299]
        // [5218F1DAFAF5C18F98BF67B4087E97AC]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-0.450442038772223,
        // -0.03640875865596] [5B4723C7617E8DB92EFD70FB1D582747]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [6E553600941A26E8C854E840AA043222]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [4.52118204120898, 8.04518857315022] [925F23A2408A91F8C3BE78A10CA1AB6B]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223] [D1BA0B2C35452C2DCB7B466788E75150]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [D74605B11A9F47E4B88E5B09C8A9CBC1]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496,
        // -0.450442038772223] [D8F5403BC4EBCB50201AD8690CEF38F4]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 2
        // children [421D6CFCA7F4DDC7E4EDC940AFB3EA36]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4C87848640EB256C94F3A8E8E57F4E6D]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4E00157D0192A2D5015B653492BD51C0]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 10 children
        // [5297F7860375C53985EF4A20AEFAE6C0]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["A10F279D95439A6D"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-47 step 1 (makeperiodic r s1 -x 2.1574353487412954 -y 2.8852143280434608 -z 1.4367525113198707 -trim -1.4808198239940626)",
        // unpublished, random/periodic-47 step 2 (repeatshape r -x 1 -y -1 -z 1): result different (canonically different:
        // unmatched TopAbs_VERTEX vertex (1.96059699961768 -0.784907939714605 -0.0440673126741919)
        // [V3FFF5E9AF59FE608BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (1.96059699961768 -0.784907939714606 -0.0440673126741919) [V3FFF5E9AF59FE608BFE91DF7416E3D37BFA68FFDA5843AB9]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (1.9605969996176869 -0.784907939714605 1.392685198645678)
        // [V3FFF5E9AF59FE627BFE91DF7416E3D2E3FF64870465CE739]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176869 -0.784907939714605 -1.48081982399406) [V3FFF5E9AF59FE627BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (1.9605969996176869 -3.6701222677580647 1.392685198645678)
        // [V3FFF5E9AF59FE627C00D5C691042BCEA3FF64870465CE739]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176869 -3.6701222677580647 -1.48081982399406) [V3FFF5E9AF59FE627C00D5C691042BCEABFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (1.9605969996176877 -0.784907939714606 1.392685198645678)
        // [V3FFF5E9AF59FE62BBFE91DF7416E3D373FF64870465CE739]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176877 -0.784907939714606 -1.48081982399406) [V3FFF5E9AF59FE62BBFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (1.9605969996176877 -3.670122267758066 1.392685198645678)
        // [V3FFF5E9AF59FE62BC00D5C691042BCED3FF64870465CE739]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (1.9605969996176877 -3.670122267758066 -1.48081982399406) [V3FFF5E9AF59FE62BC00D5C691042BCEDBFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 1.392685198645678)
        // [VBFC931FFC00AD255BFE91DF7416E3D373FF64870465CE739]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -0.0440673126741919) [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 -1.48081982399406)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -3.670122267758066 1.392685198645678) [VBFC931FFC00AD255C00D5C691042BCED3FF64870465CE739]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123612 -3.670122267758066 -1.48081982399406)
        // [VBFC931FFC00AD255C00D5C691042BCEDBFF7B17020B52ADC]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -3.67012226775807 -0.0440673126741919) [VBFC931FFC00AD255C00D5C691042BCF6BFA68FFDA5843AB9]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 1.392685198645678)
        // [VBFC931FFC00AD279BFE91DF7416E3D2E3FF64870465CE739]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -0.0440673126741919) [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -1.48081982399406)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -3.6701222677580647 1.392685198645678) [VBFC931FFC00AD279C00D5C691042BCEA3FF64870465CE739]: 0
        // native, 1 port ... 264 more unmatched TopAbs_VERTEX vertex (1.96059699961768 -3.67012226775807 -0.0440673126741919):
        // native tol=1.50000006928061E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.50000005730837E-07 closed=1
        // orientable=1 convex=1 infinite=0), history sets, extra identical
        ["CF1632FB870D1CCF"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-47 step 2 (repeatshape r -x 1 -y -1 -z 1): result different (canonically different:",
        // unpublished, random/periodic-47 step 3 (clearrepetitions r): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 -0.0440673126741919)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -1.48081982399406) [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -0.0440673126741919)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -1.48081982399406) [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [189D45B41419AEECE4CA0B20FFC86478]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [4.52118204120898,
        // 8.04518857315022] [2F0806D11E86D79C7BBC475664159917]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [38D8096A84C226206A65EB23F34F3745]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [-0.450442038772223, -0.03640875865596] [4AF3259574611796DE5BA03E6067175A]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299] [4BBA622AC618E6792C922DEF69F47C39]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [8.04518857315022, 10.4635951632299]
        // [5218F1DAFAF5C18F98BF67B4087E97AC]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-0.450442038772223,
        // -0.03640875865596] [5B4723C7617E8DB92EFD70FB1D582747]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [6E553600941A26E8C854E840AA043222]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [4.52118204120898, 8.04518857315022] [925F23A2408A91F8C3BE78A10CA1AB6B]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223] [D1BA0B2C35452C2DCB7B466788E75150]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [D74605B11A9F47E4B88E5B09C8A9CBC1]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496,
        // -0.450442038772223] [D8F5403BC4EBCB50201AD8690CEF38F4]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 2
        // children [421D6CFCA7F4DDC7E4EDC940AFB3EA36]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4C87848640EB256C94F3A8E8E57F4E6D]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 3 children
        // [4E00157D0192A2D5015B653492BD51C0]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 10 children
        // [5297F7860375C53985EF4A20AEFAE6C0]: 0 native, 1 port ... 26 more unmatched), history sets, extra identical
        ["400EB28B08BF893D"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-47 step 3 (clearrepetitions r): result different (canonically different:",
        // unpublished, random/periodic-47 step 4 (repeatshape r -x -2): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (-0.196838349123612 -0.784907939714606 -0.0440673126741919)
        // [VBFC931FFC00AD255BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123612 -0.784907939714606 -1.48081982399406) [VBFC931FFC00AD255BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.196838349123613 -0.784907939714605 -0.0440673126741919)
        // [VBFC931FFC00AD279BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.196838349123613 -0.784907939714605 -1.48081982399406) [VBFC931FFC00AD279BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-2.3542736978649117 -0.784907939714606 -0.0440673126741919)
        // [VC002D58D72D14D60BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-2.3542736978649117 -0.784907939714606 -1.48081982399406) [VC002D58D72D14D60BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-2.354273697864913 -0.784907939714605 -0.0440673126741919)
        // [VC002D58D72D14D63BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-2.354273697864913 -0.784907939714605 -1.48081982399406) [VC002D58D72D14D63BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-4.511709046606202 -0.784907939714606 -0.0440673126741919)
        // [VC0120BFD74D0F6C3BFE91DF7416E3D37BFA68FFDA5843AB9]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-4.511709046606202 -0.784907939714606 -1.48081982399406) [VC0120BFD74D0F6C3BFE91DF7416E3D37BFF7B17020B52ADC]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-4.511709046606203 -0.784907939714605 -0.0440673126741919)
        // [VC0120BFD74D0F6C4BFE91DF7416E3D2EBFA68FFDA5843AB9]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-4.511709046606203 -0.784907939714605 -1.48081982399406) [VC0120BFD74D0F6C4BFE91DF7416E3D2EBFF7B17020B52ADC]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223]
        // [012A54B7B8B8D6292F92C9DE04408660]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line [-0.450442038772223,
        // -0.03640875865596] [16214633E6CE5919AE31E30E6E10D440]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [8.04518857315022, 10.4635951632299] [17C5F05CA8BD33D60C20DFE4AF8904CF]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Line [-1.70202233639496, -0.450442038772223] [189D45B41419AEECE4CA0B20FFC86478]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Line [-1.70202233639496, -0.450442038772223] [18FF0D115A35DC36B695716521694142]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [4.52118204120898, 8.04518857315022]
        // [2F0806D11E86D79C7BBC475664159917]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [8.04518857315022,
        // 10.4635951632299] [38D8096A84C226206A65EB23F34F3745]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [-0.450442038772223, -0.03640875865596] [4235C4A20F66B3C2DB706A03646F34E0]: 0 native, 1 port ... 114 more
        // unmatched), history sets, extra identical
        ["5A1DD7B0C8CC0C9E"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-47 step 4 (repeatshape r -x -2): result different (canonically different:",
        // unpublished, random/periodic-6 step 1 (makeperiodic r s1 -z 0.99850065995363069 -trim -0.69580704561040263): result
        // different (canonically different: unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853
        // 0.302693614343228) [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX
        // vertex (0.0581366862726715 -0.409408124916853 -0.695807045610403)
        // [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 0.302693614343228) [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 -0.695807045610403)
        // [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 0.302693614343228) [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 -0.695807045610403)
        // [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 0.302693614343228) [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 -0.695807045610403)
        // [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line
        // [-1.04719879017288, -0.752477680475343] [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [5.90838386278173, 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port
        // unmatched TopAbs_EDGE edge Geom_Line [-0.752477680475343, -0.292971408131013] [318B74B5EB70FDC0CA75C808C08CF078]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [2.40369853795933, 3.8794867692202]
        // [3C4F60BEF47AD88D2FC4795DD87D0308]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [4521EB04135EE383C064AC90A6955993]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Line
        // [-0.752477680475343, -0.292971408131013] [616CDCA9AD214B18F84279E66E350427]: 1 native, 0 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [6.65798675157742, 7.02107942280996] [6E7D611BA5E5B996FEEB0317B465BE28]: 0 native, 1 port
        // unmatched TopAbs_EDGE edge Geom_Ellipse [6.65798675157742, 7.02107942280996] [7CC46F4AD24383C6B2D17CC4DFB3DC45]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [8412F33984B3A5D7ADF4E5D90810B318]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [2.40369853795933,
        // 3.8794867692202] [87A765434623F40D61144718A4020475]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [6.65798675157742, 7.02107942280996] [8F251E92EF7C2299CA77C7037737FC8C]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [2.40369853795933, 3.8794867692202] [99379B4E512E6EDC0DC72D18DA239839]: 1 native, 0 port ... 42 more
        // unmatched), history sets, extra identical
        ["26FA090DFD2784B5"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-6 step 1 (makeperiodic r s1 -z 0.99850065995363069 -trim -0.69580704561040263): result different (canonically different:",
        // unpublished, random/periodic-6 step 2 (repeatshape r -z 1): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 1.301194274296859) [V3FADC4177C7A55DABFDA33BE22CF03233FF4D1B1165D8F35]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 -0.695807045610403)
        // [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 0.302693614343228) [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 1.301194274296859)
        // [V3FADC4177C7A55DABFDA33BE22CF03353FF4D1B1165D8F35]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 1.301194274296859) [VBFBF93C840FAE22EBFE7B9D018720DCB3FF4D1B1165D8F35]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 -0.695807045610403)
        // [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 0.302693614343228) [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 1.301194274296859)
        // [VBFBF93C840FAE276BFE7B9D018720DCB3FF4D1B1165D8F35]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [2.15219514107284, 2.40369853795933] [1CDA2FD3179C2F8753FB5E40E70EBD5A]: 1 native, 0 port unmatched TopAbs_EDGE edge
        // Geom_Line [-0.752477680475343, -0.292971408131013] [318B74B5EB70FDC0CA75C808C08CF078]: 0 native, 1 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [2.40369853795933, 3.8794867692202] [3C4F60BEF47AD88D2FC4795DD87D0308]: 1 native, 0
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [7.02107942280996, 8.00501630656969]
        // [42BD52E399648FE1EB029C6BB125D4BF]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [4521EB04135EE383C064AC90A6955993]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [7.02107942280996, 8.00501630656969] [552BE2086078109B6708A8FB9CD55FAA]: 0 native, 1 port ... 88 more unmatched),
        // history sets, extra identical
        ["F017E0BF14E9C4F2"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-6 step 2 (repeatshape r -z 1): result different (canonically different:",
        // unpublished, random/periodic-6 step 3 (clearrepetitions r): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Line
        // [-0.752477680475343, -0.292971408131013] [318B74B5EB70FDC0CA75C808C08CF078]: 0 native, 1 port unmatched TopAbs_EDGE
        // edge Geom_Ellipse [2.40369853795933, 3.8794867692202] [3C4F60BEF47AD88D2FC4795DD87D0308]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [5.90838386278173, 6.65798675157742] [4521EB04135EE383C064AC90A6955993]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Line [-0.752477680475343, -0.292971408131013]
        // [616CDCA9AD214B18F84279E66E350427]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [6.65798675157742,
        // 7.02107942280996] [6E7D611BA5E5B996FEEB0317B465BE28]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [6.65798675157742, 7.02107942280996] [7CC46F4AD24383C6B2D17CC4DFB3DC45]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Line [-1.04719879017288, -0.752477680475343] [8412F33984B3A5D7ADF4E5D90810B318]: 1 native, 0 port unmatched
        // TopAbs_EDGE edge Geom_Ellipse [2.40369853795933, 3.8794867692202] [87A765434623F40D61144718A4020475]: 0 native, 1
        // port unmatched TopAbs_EDGE edge Geom_Ellipse [6.65798675157742, 7.02107942280996]
        // [8F251E92EF7C2299CA77C7037737FC8C]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_Ellipse [2.40369853795933,
        // 3.8794867692202] [99379B4E512E6EDC0DC72D18DA239839]: 1 native, 0 port ... 42 more unmatched), history sets, extra
        // identical
        ["1F17F28E9673C57B"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-6 step 3 (clearrepetitions r): result different (canonically different:",
        // unpublished, random/periodic-6 step 4 (repeatshape r -z -2): result different (canonically different: unmatched
        // TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03233FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0323BFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916853 -1.69430770556403)
        // [V3FADC4177C7A55DABFDA33BE22CF0323BFFB1BE2658C2206]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916853 -2.692808365517663) [V3FADC4177C7A55DABFDA33BE22CF0323C0058ADF1CC2593F]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 0.302693614343228)
        // [V3FADC4177C7A55DABFDA33BE22CF03353FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -0.695807045610403) [V3FADC4177C7A55DABFDA33BE22CF0335BFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (0.0581366862726715 -0.409408124916854 -1.69430770556403)
        // [V3FADC4177C7A55DABFDA33BE22CF0335BFFB1BE2658C2206]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (0.0581366862726715 -0.409408124916854 -2.692808365517663) [V3FADC4177C7A55DABFDA33BE22CF0335C0058ADF1CC2593F]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE22EBFE7B9D018720DCB3FD35F550993FB19]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE22EBFE7B9D018720DCBBFE6440D23272351]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050481 -0.741432235474741 -1.69430770556403)
        // [VBFBF93C840FAE22EBFE7B9D018720DCBBFFB1BE2658C2206]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050481 -0.741432235474741 -2.692808365517663) [VBFBF93C840FAE22EBFE7B9D018720DCBC0058ADF1CC2593F]: 1
        // native, 0 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 0.302693614343228)
        // [VBFBF93C840FAE276BFE7B9D018720DCB3FD35F550993FB19]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -0.695807045610403) [VBFBF93C840FAE276BFE7B9D018720DCBBFE6440D23272351]: 0
        // native, 1 port unmatched TopAbs_VERTEX vertex (-0.123348728050482 -0.741432235474741 -1.69430770556403)
        // [VBFBF93C840FAE276BFE7B9D018720DCBBFFB1BE2658C2206]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
        // (-0.123348728050482 -0.741432235474741 -2.692808365517663) [VBFBF93C840FAE276BFE7B9D018720DCBC0058ADF1CC2593F]: 0
        // native, 1 port unmatched TopAbs_EDGE edge Geom_Line [-1.04719879017288, -0.752477680475343]
        // [104797E5B510DB5715F2A6E7E6F29B8D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse [5.90838386278173,
        // 6.65798675157742] [1254230945C4EDA8F9F36C39859B96C1]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_Ellipse
        // [2.15219514107284, 2.40369853795933] [138DA7755030C6D8F5907939BBB9E8D2]: 0 native, 1 port unmatched TopAbs_EDGE edge
        // Geom_Ellipse [5.90838386278173, 6.65798675157742] [185347844CCEB30A325450F8E397B0E8]: 1 native, 0 port ... 134 more
        // unmatched), history sets, extra identical
        ["B552C538EA041A86"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): unpublished, random/periodic-6 step 4 (repeatshape r -z -2): result different (canonically different:",
    };

    internal sealed record Step(string[] Words, Dictionary<string, string> Shapes, string Native);

    internal sealed record Case(string Name, List<Step> Steps);

    internal static readonly Lazy<List<Case>> Cases = new(ReadCases);

    private static List<Case> ReadCases()
    {
        using Stream aRes = typeof(BOPAlgo_ConnectedNativeTests).Assembly.GetManifestResourceStream("BOPAlgo.Recordings.connected.txt.gz")!;
        using GZipStream aZip = new(aRes, CompressionMode.Decompress);
        using StreamReader aReader = new(aZip, Encoding.Latin1);
        string aText = aReader.ReadToEnd();
        int aPos = 0;
        string Line()
        {
            int anEnd = aText.IndexOf('\n', aPos);
            string aL = aText[aPos..anEnd];
            aPos = anEnd + 1;
            return aL;
        }
        string Block(string theLine, string theTag)
        {
            int aLen = int.Parse(theLine[(theLine.LastIndexOf(' ') + 1)..], CultureInfo.InvariantCulture);
            Assert.StartsWith(theTag, theLine, StringComparison.Ordinal);
            string aB = aText.Substring(aPos, aLen);
            aPos += aLen + 1;
            return aB;
        }
        List<Case> aCases = [];
        while (aPos < aText.Length)
        {
            string aHead = Line();
            Assert.StartsWith("case ", aHead, StringComparison.Ordinal);
            Case aCase = new(aHead[5..], []);
            for (string aL = Line(); aL != "endcase"; aL = Line())
            {
                int aNb = int.Parse(aL[5..], CultureInfo.InvariantCulture);
                string[] aWords = [.. Enumerable.Range(0, aNb).Select(_ => Line()[2..])];
                Dictionary<string, string> aShapes = new(StringComparer.Ordinal);
                string aNext = Line();
                while (aNext.StartsWith("shape ", StringComparison.Ordinal))
                {
                    string aKey = aNext[6..aNext.LastIndexOf(' ')];
                    aShapes[aKey] = Block(aNext, "shape ");
                    aNext = Line();
                }
                aCase.Steps.Add(new Step(aWords, aShapes, Block(aNext, "dump ")));
            }
            aCases.Add(aCase);
        }
        return aCases;
    }

    private static Shape Read(string theText)
    {
        BrepTools.Read(out Shape aShape, new StringReader(theText));
        return aShape;
    }

    private static int DirID(string theKey) => theKey.ToLowerInvariant() switch { "-x" => 0, "-y" => 1, "-z" => 2, _ => -1 };

    private static double Atof(string theWord) => double.Parse(theWord, CultureInfo.InvariantCulture);

    private static string Alerts(Report theReport, Gravity theGravity)
    {
        StringBuilder aB = new();
        foreach (Alert anAlert in theReport.GetAlerts(theGravity))
        {
            aB.Append(' ').Append(anAlert.GetMessageKey());
        }
        return aB.ToString();
    }

    private static void Block(StringBuilder theB, string theTag, string theText)
        => theB.Append(theTag).Append(' ').Append(Encoding.Latin1.GetByteCount(theText)).Append('\n').Append(theText).Append('\n');

    private static string Dump(Report theReport, Shape theResult, List<Shape> theArgs,
                               History? theHistory, string theExtra)
    {
        StringBuilder aB = new();
        aB.Append("errors").Append(Alerts(theReport, Gravity.Fail)).Append("\nwarnings")
          .Append(Alerts(theReport, Gravity.Warning)).Append('\n');
        Block(aB, "result", theResult.IsDefault ? "" : BRepTextComparison.Write(theResult));
        Block(aB, "history", DeterminismHarness.HistoryText(theArgs, theResult, theHistory));
        Block(aB, "extra", theExtra);
        return aB.ToString();
    }

    private static string Indices(IEnumerable<Shape> theList, IndexedSet<Shape> theMap, bool theSort)
    {
        IEnumerable<int> aV = theList.Select(s => theMap.IndexOf(s) + 1);
        if (theSort)
        {
            aV = aV.Order();
        }
        return string.Concat(aV.Select(i => " " + i.ToString(CultureInfo.InvariantCulture)));
    }

    private static IndexedSet<Shape> Map(IEnumerable<Shape> theShapes)
    {
        var aMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        foreach (Shape aS in theShapes)
        {
            Exploration.MapShapes(aS, aMap);
        }
        return aMap;
    }

    private static string Twins(MakePeriodicAlgorithm theMaker, Shape theResult)
    {
        if (theResult.IsDefault)
        {
            return "";
        }
        StringBuilder aB = new();
        var aMap = Map([theResult]);
        for (int i = 1; i <= aMap.Count; ++i)
        {
            NCollection_List<Shape> aT = theMaker.InternalGetTwins(aMap[i - 1]);
            if (!aT.IsEmpty())
            {
                aB.Append(CultureInfo.InvariantCulture, $"t {i}:{Indices(aT, aMap, true)}\n");
            }
        }
        return aB.ToString();
    }

    private static string Materials(MakeConnectedAlgorithm theTool, Shape theResult, List<Shape> theArgs)
    {
        if (theResult.IsDefault)
        {
            return "";
        }
        StringBuilder aB = new();
        var aMap = Map([theResult]);
        var anArgMap = Map(theArgs);
        for (int i = 1; i <= aMap.Count; ++i)
        {
            NCollection_List<Shape> aP = theTool.InternalMaterialsOnPositiveSide(aMap[i - 1]);
            NCollection_List<Shape> aN = theTool.InternalMaterialsOnNegativeSide(aMap[i - 1]);
            NCollection_List<Shape> aO = theTool.InternalGetOrigins(aMap[i - 1]);
            if (aP.IsEmpty() && aN.IsEmpty() && aO.IsEmpty())
            {
                continue;
            }
            aB.Append(CultureInfo.InvariantCulture,
                      $"m {i} +{Indices(aP, anArgMap, false)} -{Indices(aN, anArgMap, false)} o{Indices(aO, anArgMap, false)}\n");
        }
        return aB.ToString();
    }

    /// <summary>The replay state of a case: one periodicity maker and one connection tool, as BOPTest's.</summary>
    private sealed class State(bool thePublish, bool theParallel)
    {
        public readonly MakePeriodicAlgorithm Periodic = new();
        public List<Shape> PeriodicArgs = [];
        public readonly MakeConnectedAlgorithm Connected = new();
        public List<Shape> ConnectedArgs = [];
        public readonly bool Publish = thePublish;
        public readonly bool Parallel = theParallel;
    }

    private static string Run(State theState, Step theStep, Dictionary<string, Shape> theShapes)
    {
        string[] a = theStep.Words;
        int n = a.Length;
        Shape Shape(string theName) => theShapes.TryGetValue(theName, out Shape aS) ? aS : new Shape();
        MakePeriodicAlgorithm aM = theState.Periodic;
        MakeConnectedAlgorithm aT = theState.Connected;
        switch (a[0])
        {
            case "makeperiodic":
            {
                Shape aS = Shape(a[2]);
                aM.Clear();
                aM.SetShape(aS);
                aM.SetRunParallel(theState.Parallel);
                theState.PeriodicArgs = [aS];
                for (int i = 3; i < n;)
                {
                    int anID = DirID(a[i]);
                    aM.MakePeriodic(anID, true, Atof(a[++i]));
                    ++i;
                    if (n > i + 1 && a[i] == "-trim")
                    {
                        aM.SetTrimmed(anID, false, Atof(a[++i]));
                        ++i;
                    }
                }
                aM.Perform();
                Shape aR = aM.HasErrors ? new Shape() : theState.Publish ? aM.Shape() : aM.InternalShape();
                return Dump(aM.GetReport(), aR, theState.PeriodicArgs, aM.InternalHistory(), Twins(aM, aR));
            }
            case "repeatshape":
            case "clearrepetitions":
            {
                Shape aR;
                if (a[0] == "repeatshape")
                {
                    for (int i = 2; i < n; ++i)
                    {
                        int anID = DirID(a[i]);
                        aM.InternalRepeatShape(anID, int.Parse(a[++i], CultureInfo.InvariantCulture));
                    }
                    aR = aM.HasErrors ? new Shape() : theState.Publish ? aM.RepeatedShape() : aM.InternalRepeatedShape();
                }
                else
                {
                    aM.ClearRepetitions();
                    aR = theState.Publish ? aM.Shape() : aM.InternalShape();
                }
                return Dump(aM.GetReport(), aR, theState.PeriodicArgs, aM.InternalHistory(), Twins(aM, aR));
            }
            case "makeconnected":
            {
                aT.Clear();
                aT.SetRunParallel(theState.Parallel);
                theState.ConnectedArgs = [];
                for (int i = 2; i < n; ++i)
                {
                    Shape aS = Shape(a[i]);
                    if (!aS.IsDefault)
                    {
                        aT.AddArgument(aS);
                        theState.ConnectedArgs.Add(aS);
                    }
                }
                aT.Perform();
                Shape aR = aT.HasErrors ? new Shape() : theState.Publish ? aT.Shape() : aT.InternalShape();
                return Dump(aT.GetReport(), aR, theState.ConnectedArgs, aT.InternalHistory(), Materials(aT, aR, theState.ConnectedArgs));
            }
            case "cmakeperiodic":
            {
                var aParams = new MakePeriodicAlgorithm.PeriodicityParams();
                for (int i = 2; i < n;)
                {
                    int anID = DirID(a[i]);
                    aParams.myPeriodic[anID] = true;
                    aParams.myPeriod[anID] = Atof(a[++i]);
                    ++i;
                    if (n > i + 1 && a[i] == "-trim")
                    {
                        aParams.myIsTrimmed[anID] = false;
                        aParams.myPeriodFirst[anID] = Atof(a[++i]);
                        ++i;
                    }
                }
                aT.MakePeriodic(aParams);
                break;
            }
            case "crepeatshape":
                for (int i = 2; i < n; ++i)
                {
                    int anID = DirID(a[i]);
                    aT.RepeatShape(anID, int.Parse(a[++i], CultureInfo.InvariantCulture));
                }
                break;
            case "cclearrepetitions":
                aT.ClearRepetitions();
                break;
            default:
                throw new InvalidOperationException(a[0]);
        }
        Shape aCR = aT.HasErrors ? new Shape() : theState.Publish ? aT.PeriodicShape() : aT.InternalPeriodicShape();
        return Dump(aT.GetReport(), aCR, theState.ConnectedArgs, aT.InternalHistory(),
                    Materials(aT, aCR, theState.ConnectedArgs) + Twins(aT.PeriodicityTool(), aCR));
    }

    /// <summary>The port's dumps of a case's steps.</summary>
    internal static List<string> Replay(Case theCase, bool thePublish, bool theParallel = false)
    {
        State aState = new(thePublish, theParallel);
        List<string> aDumps = [];
        foreach (Step aStep in theCase.Steps)
        {
            Dictionary<string, Shape> aShapes = aStep.Shapes.ToDictionary(p => p.Key, p => Read(p.Value), StringComparer.Ordinal);
            try
            {
                aDumps.Add(Run(aState, aStep, aShapes));
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                aDumps.Add("throws\n");
            }
        }
        return aDumps;
    }

    private static string Section(string theDump, string theTag)
    {
        int aStart = theDump.IndexOf("\n" + theTag + " ", StringComparison.Ordinal) + 1;
        if (aStart == 0)
        {
            return "";
        }
        int aLineEnd = theDump.IndexOf('\n', aStart);
        int aLen = int.Parse(theDump[(theDump.LastIndexOf(' ', aLineEnd) + 1)..aLineEnd], CultureInfo.InvariantCulture);
        return theDump.Substring(aLineEnd + 1, aLen);
    }

    /// <summary>The dump with the indices of each history list sorted.</summary>
    private static string SortedHistory(string theDump, bool theDistinct = false)
        => System.Text.RegularExpressions.Regex.Replace(theDump, @"([MG])\[([0-9 ]*)\]", m =>
        {
            IEnumerable<int> aV = m.Groups[2].Value.Split(' ', StringSplitOptions.RemoveEmptyEntries)
                                                   .Select(x => int.Parse(x, CultureInfo.InvariantCulture)).Order();
            return m.Groups[1].Value + "[" + string.Join(' ', theDistinct ? aV.Distinct() : aV) + "]";
        });

    /// <summary>How a step compares: identical, identical but for Free flags, canonically identical, or different.</summary>
    internal static string Compare(string theNative, string thePort, bool theRepeated)
    {
        if (theNative == thePort)
        {
            return "identical";
        }
        if (theNative.StartsWith("throws", StringComparison.Ordinal) || thePort.StartsWith("throws", StringComparison.Ordinal))
        {
            return "different: throws";
        }
        // the alerts
        string Head(string theD) => theD[..theD.IndexOf("\nresult ", StringComparison.Ordinal)];
        if (Head(theNative) != Head(thePort))
        {
            return "different: alerts " + DeterminismHarness.FirstDifference(Head(theNative), Head(thePort));
        }
        // the result: bytes, then Free masked, then canonically
        string aNR = Section(theNative, "result"), aPR = Section(thePort, "result");
        string aResult;
        if (aNR == aPR)
        {
            aResult = "identical";
        }
        else if (BRepTextComparison.Compare(aNR, aPR).IsIdenticalMaskingFree)
        {
            aResult = "free";
        }
        else
        {
            CanonicalComparison aC = CanonicalShapeComparer.Compare(Read(aNR), Read(aPR));
            aResult = aC.IsIdentical ? "canonical" : "different (" + aC + ")";
        }
        // the history: as sets (BRepTools_History merges through address-ordered maps natively), then allowing the
        // entries of the copied input sub-shapes (unmodified natively, modified into their copies in the port)
        string aNH = Section(theNative, "history"), aPH = Section(thePort, "history");
        string aHistory;
        if (aNH == aPH)
        {
            aHistory = "identical";
        }
        else if (SortedHistory(aNH) == SortedHistory(aPH))
        {
            aHistory = "sets";
        }
        else if (SortedHistory(aNH, true) == SortedHistory(aPH, true))
        {
            aHistory = "sets (multiplicity)";
        }
        else if (InPlaceOnly(SortedHistory(aNH, true), SortedHistory(aPH, true)))
        {
            aHistory = "in-place";
        }
        else
        {
            aHistory = "different (" + DeterminismHarness.FirstDifference(SortedHistory(aNH), SortedHistory(aPH)) + ")";
        }
        string aNE = Section(theNative, "extra"), aPE = Section(thePort, "extra");
        string anExtra = CompareExtra(aNE, aPE, theRepeated);
        return $"result {aResult}, history {aHistory}, extra {anExtra}";
    }

    // The twins (t lines) and the materials and origins (m lines): identical; or "in-place" when the port's only extra
    // origins are those of the copied input sub-shapes (an origin where native has none, on a shape with no materials
    // or with the same materials); twins after a repetition may differ in their groups, which OCCT's UpdateTwins makes
    // by iterating an address-ordered map ("twins order")
    private static string CompareExtra(string theNative, string thePort, bool theRepeated)
    {
        if (theNative == thePort)
        {
            return "identical";
        }
        static Dictionary<string, string> Lines(string theText, char theKind) =>
            theText.Split('\n', StringSplitOptions.RemoveEmptyEntries).Where(l => l[0] == theKind)
                   .ToDictionary(l => l[2..l.IndexOfAny([' ', ':'], 2)], l => l, StringComparer.Ordinal);
        Dictionary<string, string> aNM = Lines(theNative, 'm'), aPM = Lines(thePort, 'm');
        Dictionary<string, string> aNT = Lines(theNative, 't'), aPT = Lines(thePort, 't');
        bool anInPlace = false;
        foreach ((string aKey, string aP) in aPM)
        {
            string aMaterials = aP[..aP.IndexOf(" o", StringComparison.Ordinal)];
            string anOrigins = aP[(aP.IndexOf(" o", StringComparison.Ordinal) + 2)..];
            if (aNM.TryGetValue(aKey, out string? aN))
            {
                if (aN == aP)
                {
                    continue;
                }
                if (aN == aMaterials + " o" && anOrigins.Count(c => c == ' ') == 1)
                {
                    anInPlace = true;
                    continue;
                }
                return "different (" + aN + " / " + aP + ")";
            }
            if (aMaterials.EndsWith("+ -", StringComparison.Ordinal) && anOrigins.Count(c => c == ' ') == 1)
            {
                anInPlace = true;
                continue;
            }
            return "different (port only: " + aP + ")";
        }
        if (aNM.Keys.Any(k => !aPM.ContainsKey(k)))
        {
            return "different (native only: " + aNM[aNM.Keys.First(k => !aPM.ContainsKey(k))] + ")";
        }
        bool aTwinsEqual = aNT.Count == aPT.Count && aNT.All(p => aPT.TryGetValue(p.Key, out string? aT) && aT == p.Value);
        if (!aTwinsEqual)
        {
            if (!theRepeated)
            {
                return "different (twins)";
            }
            return anInPlace ? "in-place, twins order" : "twins order";
        }
        return anInPlace ? "in-place" : "identical";
    }

    // True if the histories differ only by lines where native's modified list is empty and the port's holds one shape,
    // the copy of an input sub-shape that native's result holds itself
    private static bool InPlaceOnly(string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        if (aN.Length != aP.Length)
        {
            return false;
        }
        for (int i = 0; i < aN.Length; ++i)
        {
            if (aN[i] == aP[i])
            {
                continue;
            }
            int aNM = aN[i].IndexOf(" M[]", StringComparison.Ordinal);
            if (aNM < 0)
            {
                return false;
            }
            string aPrefix = aN[i][..aNM];
            if (!aP[i].StartsWith(aPrefix + " M[", StringComparison.Ordinal))
            {
                return false;
            }
            string aPM = aP[i][(aNM + 3)..aP[i].IndexOf(']', aNM)];
            if (aPM.Contains(' ', StringComparison.Ordinal) || aPM.Length == 0)
            {
                return false;
            }
            if (aN[i][(aNM + 4)..] != aP[i][(aP[i].IndexOf(']', aNM) + 1)..])
            {
                return false;
            }
        }
        return true;
    }

    private void CompareAll(bool thePublish)
    {
        Dictionary<string, int> aCounts = new(StringComparer.Ordinal);
        List<string> aDiffs = [], aCanonical = [];
        int aSteps = 0;
        foreach (Case aCase in Cases.Value)
        {
            List<string> aPort = Replay(aCase, thePublish);
            bool aRepeated = false;
            for (int i = 0; i < aCase.Steps.Count; ++i)
            {
                ++aSteps;
                string aCommand = aCase.Steps[i].Words[0];
                aRepeated = aCommand is "repeatshape" or "crepeatshape" || (aRepeated && aCommand is not ("clearrepetitions" or "cclearrepetitions" or "makeperiodic" or "cmakeperiodic" or "makeconnected"));
                string aResult = Compare(aCase.Steps[i].Native, aPort[i], aRepeated);
                string aKey = aResult.Contains("different", StringComparison.Ordinal) ? "different" : aResult;
                aCounts[aKey] = aCounts.GetValueOrDefault(aKey) + 1;
                if (aKey == "different")
                {
                    aDiffs.Add($"{aCase.Name} step {i + 1} ({string.Join(' ', aCase.Steps[i].Words)}): {aResult}");
                }
                else if (aResult.Contains("canonical", StringComparison.Ordinal))
                {
                    aCanonical.Add($"{aCase.Name} step {i + 1} ({string.Join(' ', aCase.Steps[i].Words)}): {aResult}");
                }
            }
        }
        output.WriteLine($"{Cases.Value.Count} cases, {aSteps} steps, {(thePublish ? "published" : "unpublished")}: "
                         + string.Join(", ", aCounts.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => $"{p.Key} {p.Value}")));
        foreach (string aD in aDiffs.Concat(aCanonical))
        {
            output.WriteLine(aD);
        }
        KnownDifferences.Check(output, aDiffs.Select(d => (thePublish ? "published, " : "unpublished, ") + d), Known,
                               k => k.Contains(thePublish ? ": published, " : ": unpublished, ", StringComparison.Ordinal));
        // Unpublished, every result is native's bytes (Free masked). Published, the connected shape handed out by
        // makeconnected is never written, where native's later trims see the writes of its repetitions: the trim of
        // the corpus's mkconnected/A2 after repetitions is then canonically identical only
        Assert.True(thePublish ? aCanonical.Count <= 2 : aCanonical.Count == 0);
    }

    /// <summary>The steps read the algorithms' unfrozen results, as native's do.</summary>
    [Fact]
    public void Unpublished_steps_as_native()
    {
        CompareAll(false);
    }

    /// <summary>Each step's result published first, as Draw-lite's commands do.</summary>
    [Fact]
    public void Published_steps_as_native()
    {
        CompareAll(true);
    }

    /// <summary>Serial = parallel: every case replayed with the parallel flag at several degrees gives the serial dumps.</summary>
    [Fact]
    public void Serial_equals_parallel()
    {
        foreach (Case aCase in Cases.Value.Where((_, i) => i % 3 == 0))
        {
            string aSerial = string.Concat(Replay(aCase, false));
            string aReference = DeterminismHarness.AssertSerialEqualsParallel(() => string.Concat(Replay(aCase, false, true)), 1, 2,
                                                                              Environment.ProcessorCount);
            Assert.Equal(aSerial, aReference);
        }
    }

    /// <summary>The frozen inputs are never written.</summary>
    [Fact]
    public void Inputs_are_unchanged()
    {
        foreach (Case aCase in Cases.Value.Where((_, i) => i % 2 == 0))
        {
            State aState = new(false, false);
            foreach (Step aStep in aCase.Steps)
            {
                Dictionary<string, Shape> aShapes = aStep.Shapes.ToDictionary(p => p.Key, p => Read(p.Value), StringComparer.Ordinal);
                try
                {
                    Run(aState, aStep, aShapes);
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                }
                foreach ((string aKey, Shape aS) in aShapes)
                {
                    Assert.Equal(BRepTextComparison.Write(Read(aStep.Shapes[aKey])), BRepTextComparison.Write(aS));
                }
            }
        }
    }

    /// <summary>
    /// A debugging aid, idle unless <c>BOREC_CASE</c> (a case name) and <c>BOREC_OUT</c> (a directory) are set: writes
    /// native's and the port's dumps of the case's steps.
    /// </summary>
    [Fact]
    public void Debug_WriteCase()
    {
        string? aName = Environment.GetEnvironmentVariable("BOREC_CASE");
        string? aDir = Environment.GetEnvironmentVariable("BOREC_OUT");
        if (aName is null || aDir is null)
        {
            return;
        }
        Case aCase = Cases.Value.Single(c => c.Name == aName);
        File.WriteAllText(Path.Combine(aDir, "native.txt"), string.Concat(aCase.Steps.Select(s => s.Native)));
        File.WriteAllText(Path.Combine(aDir, "port.txt"), string.Concat(Replay(aCase, false)));
        File.WriteAllText(Path.Combine(aDir, "port-published.txt"), string.Concat(Replay(aCase, true)));
    }
}
