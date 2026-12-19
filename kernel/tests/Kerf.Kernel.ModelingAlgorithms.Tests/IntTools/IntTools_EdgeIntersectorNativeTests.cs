// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Xunit.Abstractions;
using Kerf.Engine.Extrema;
using static Kerf.Kernel.ModelingAlgorithms.Tests.EdgeIntersectorRecordings;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// IntTools_EdgeEdge, IntTools_EdgeFace and IntTools_BeanFaceIntersector against native OCCT's results recorded by
/// tools/edgerec (decision 754): the common parts (types, ranges, vertex parameters, bounding points) bit for bit, on
/// pairs of edges and faces of data/occ shapes moved against themselves and crossed by probe edges. Runs on a circular
/// edge may differ in the last bits, where .NET's and MSVC's sine and cosine differ (decision 754): they must give the
/// same common parts (counts, types, flags) with every value within 1e-8 relative; the others must be identical, but for
/// the runs a deliberate change of Kerf's moves off native's in the last bits, each pinned to what it gives now
/// (<see cref="Pinned"/>).
/// </summary>
public class IntTools_EdgeIntersectorNativeTests(ITestOutputHelper theOutput)
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // shell1-self edge/face runs with a reused context: EF 23 20 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["82DA663FF0C2E0B2"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 23 20 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 43 9 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["F80DAD7123E40C4F"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 43 9 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 51 22 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["058B30C3FC833545"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 51 22 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 56 68 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["82D1C3B459D03900"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 56 68 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 63 24 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["39B86C88EBBF77E6"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 63 24 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 65 73 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["5D8F1D7E1C3C4CB4"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 65 73 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 111 40 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["8F7A8BF4EA87536E"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 111 40 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 163 86 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["B310721A4601A189"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 163 86 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 208 97 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["5EBED4DE9894175F"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 208 97 L1 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 2 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["A901283125969F43"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 2 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["3F9E25103A4BF5A1"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 8 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["2AEEB2833556C489"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 8 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["6A8A1AF83F952A3A"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["243730434C84AEC1"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 14 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["F944CFA10C23987F"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 14 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 16 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["7BA0B9DB19296F16"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 16 3 L0 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 23 20 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["74080A3AB69826BC"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 23 20 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 43 9 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["439BC03C4582A051"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 43 9 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 51 22 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["994C6B19095E2557"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 51 22 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 56 68 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["8903ECD83A17F87A"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 56 68 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 63 24 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["1C07D0A2F3167D13"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 63 24 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 65 73 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["836A1294EAAEC753"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 65 73 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 111 40 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["4C95B28E6710C6C8"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 111 40 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 163 86 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["2CFEDDFBB2A2B797"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 163 86 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["8D03C24776B9301C"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["DE3EF5D1AFF1AA7F"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["A657F7EDEAF80FBD"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["CB82588872816265"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["0B037373ECF5A785"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["66BEA74687F53846"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["F3BD0552DF6E6D87"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 16 3 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["E4C4C1849924E51B"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 16 3 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere native 1 0 4001d435abf52581 0 port
        // 1 0 4001d435abf52584 0
        ["3D5D7F1BF9E3F38A"] = "decision 2686, boxes past a B-spline's knots (21f26b033): ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus native 1 0 401abc39448b548e 0 port 1 0
        // 401abc392b3d0377 0
        ["77A67F0DED0F2878"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus",
        // bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus native 1 0 3fc73c1b0b1b1382 0 port 1 0
        // 3fc73c1b0b1ab4ac 0
        ["37FD11AA7786B91E"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus",
        // bottle-self edge/face runs with a reused context: EF 12 8 L0 Line Torus native 1 0 3e8421f65600009f 0 port 1 0
        // 7fefffffffffffff 0
        ["7EB68EF1E3259B49"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs with a reused context: EF 12 8 L0 Line Torus",
        // bottle-self edge/face runs with a reused context: EF 87 42 L0 Line Torus native 1 0 3d1768ce6d3c11e0 0 port 1 0
        // 3d496c993f2ddac8 0
        ["81DFFA97FCF80740"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs with a reused context: EF 87 42 L0 Line Torus",
        // crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane native 1 0 400922407f6a3b9a 0
        // port 1 0 40092240b848cca7 0
        ["EB8BB721E1346896"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane native 1 0 4021e1b984cf533b 0
        // port 1 0 4021e1b983d54318 0
        ["08039D156E4E79E1"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane native 1 0 4024ded7e661efd8 0
        // port 1 0 4024ded7e6463a16 0
        ["ABFD94161DDB6767"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane native 1 0 4022f3ce2dfdac85 0
        // port 1 0 4022f3ce2dc0399f 0
        ["0388CC24FAA63E91"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane native 1 0 400896c2ad0b6d20 0
        // port 1 0 400896c2b5aab779 0
        ["8309BFDCE9A0831A"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane",
        // ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere native 1 0 4001d435abf52581 0 port 1 0
        // 4001d435abf52584 0
        ["AB1457E7741B4A75"] = "decision 2686, boxes past a B-spline's knots (21f26b033): ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus native 1 0 401abc39448b548e 0 port 1 0
        // 401abc392b3d0377 0
        ["9CBD709146942EC8"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus",
        // bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus native 1 0 3fc73c1b0b1b1382 0 port 1 0
        // 3fc73c1b0b1ab4ac 0
        ["898E26C5CABDE73A"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus",
        // bottle-self edge/face runs (fresh context): EF 12 8 L0 Line Torus native 1 0 3e8421f65600009f 0 port 1 0
        // 7fefffffffffffff 0
        ["CD6C403F6AE292E9"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs (fresh context): EF 12 8 L0 Line Torus",
        // bottle-self edge/face runs (fresh context): EF 87 42 L0 Line Torus native 1 0 3d1768ce6d3c11e0 0 port 1 0
        // 3d496c993f2ddac8 0
        ["BF24446A9F73AD57"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs (fresh context): EF 87 42 L0 Line Torus",
        // crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane native 1 0 400922407f6a3b9a 0 port 1
        // 0 40092240b848cca7 0
        ["014130E55162C19F"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane native 1 0 4021e1b984cf533b 0 port 1
        // 0 4021e1b983d54318 0
        ["3295E907E07E26BA"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane native 1 0 4024ded7e661efd8 0 port 1
        // 0 4024ded7e6463a16 0
        ["D2326A0EE60F6F9F"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane native 1 0 4022f3ce2dfdac85 0 port 1
        // 0 4022f3ce2dc0399f 0
        ["ADE32E4C4D8968E6"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane native 1 0 400896c2ad0b6d20 0 port 1
        // 0 400896c2b5aab779 0
        ["F9A61CE04C559B97"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane",
    };

    /// <summary>
    /// The edge/face runs that a deliberate change moves off native's values, by case and the run's edge and face: what the
    /// port gives now, to the bit, which must also be within 1e-12 relative of native's.
    /// </summary>
    private static readonly Dictionary<(string Case, int Edge, int Face), string> Pinned = new()
    {
        // Unit 15Y2, decision 2282: the samples of this line beside the B-spline face are told apart along their own
        // directions, so the extremum that finds the crossing is given a smaller sample of the face than the boxes left
        // it, and ends 11 to 13 units in the last place from native's (under 2e-15 of the parameter)
        [("mat-probes", 28, 1)] = "1 0 7fefffffffffffff 1 | 7 1 401dabddc4d2c26c 401dabde0138a448 0 401dabdde305b35a 0000000000000000 0 "
                                  + "408aceeee708916b 408a84cade07b59b 401c84fd4a14d940 408aceeee6e50880 408a84cade34d272 401c84fd7f37b183",
    };

    /// <summary>
    /// Decision 2423: a sample of the root finder exactly on its target is a root, where 8.0.1 kept it only if the
    /// function was off the target half a step on. In this run the edge's nearest approach to the face is on such a
    /// sample: its distance is 0, where native's is 9.2e-8, at 1 common part either way. Every other run is native's
    /// (the test above, with 8.0.1's rule).
    /// </summary>
    [Fact]
    public void EdgeFace_TakesARootOnASample()
    {
        Case aCase = Cases["topcover-self"];
        EFRun aRun = aCase.EF.Single(r => r.I == 5 && r.J == 4);
        Assert.Equal("1 0 3e78c36c00000000 0", aRun.Native);
        Assert.Equal("1 0 0000000000000000 0", RunEF(Edge(aCase, aCase.EA, aRun.I), Face(aCase, aRun.J), new IntersectionContext()));
        int aNbOff = 0;
        // the other runs with OCCT's curve/surface extrema alone: lane GCS's nearer pairs move ten of them (listed in
        // EdgeFace_GivesNativeCommonParts_WithFreshAndReusedContexts), which is not this rule's doing
        GenExtCS.t_asOcct = true;
        try
        {
            foreach (EFRun anOther in aCase.EF.Where(r => r != aRun))
            {
                string aPort = RunEF(Edge(aCase, aCase.EA, anOther.I), Face(aCase, anOther.J), new IntersectionContext());
                Assert.True(Agrees(anOther.Native, aPort, IsCircle(Edge(aCase, aCase.EA, anOther.I)), ref aNbOff),
                            $"EF {anOther.I} {anOther.J} moves too: {aPort}");
            }
        }
        finally
        {
            GenExtCS.t_asOcct = false;
        }
    }

    /// <summary>
    /// Same tokens, except that 16-digit hex doubles may differ by 1e-8 relative (to max(1, |a|, |b|)) when
    /// <paramref name="isCircle"/>.
    /// </summary>
    private static bool Agrees(string theNative, string thePort, bool isCircle, ref int theNbNear) =>
        Agrees(theNative, thePort, isCircle ? 1.0e-8 : 0.0, ref theNbNear);

    private static bool Agrees(string theNative, string thePort, double theTolerance, ref int theNbNear)
    {
        if (theNative == thePort)
        {
            return true;
        }
        if (theTolerance == 0.0)
        {
            return false;
        }
        string[] n = theNative.Split(' '), p = thePort.Split(' ');
        if (n.Length != p.Length)
        {
            return false;
        }
        for (int i = 0; i < n.Length; i++)
        {
            if (n[i] == p[i])
            {
                continue;
            }
            if (n[i].Length != 16 || p[i].Length != 16)
            {
                return false;
            }
            double a = BitConverter.Int64BitsToDouble(Convert.ToInt64(n[i], 16));
            double b = BitConverter.Int64BitsToDouble(Convert.ToInt64(p[i], 16));
            if (!(Math.Abs(a - b) <= theTolerance * Math.Max(1.0, Math.Max(Math.Abs(a), Math.Abs(b)))))
            {
                return false;
            }
        }
        theNbNear++;
        return true;
    }

    private static bool IsCircle(in global::Kerf.Topology.Edge theE) => new EdgeCurveAdaptor(theE).GetType() == CurveKind.Circle;

    private void Report(string theCase, List<string> theMismatches, int theTotal, string theWhat)
    {
        foreach (string aLine in theMismatches.Take(40))
        {
            theOutput.WriteLine(aLine);
        }
        KnownDifferences.Check(theOutput, theMismatches.Select(m => $"{theCase} {theWhat}: {m}"), Known, k => k.Contains($": {theCase} {theWhat}: ", StringComparison.Ordinal));
    }

    [Theory]
    [MemberData(nameof(CaseNames), MemberType = typeof(EdgeIntersectorRecordings))]
    public void EdgeEdge_GivesNativeCommonParts(string theCase)
    {
        Case aCase = Cases[theCase];
        List<string> aMismatches = [];
        int aNbNear = 0;
        foreach (EERun aRun in aCase.EE)
        {
            global::Kerf.Topology.Edge aE1 = Edge(aCase, aCase.EA, aRun.I), aE2 = Edge(aCase, aCase.EB, aRun.J);
            string aPort = RunEE(aE1, aE2, aRun.Variant);
            if (!Agrees(aRun.Native, aPort, IsCircle(aE1) || IsCircle(aE2), ref aNbNear))
            {
                aMismatches.Add($"EE {aRun.I} {aRun.J} {aRun.Variant}\n  native {aRun.Native}\n  port   {aPort}");
            }
        }
        theOutput.WriteLine($"{theCase}: {aCase.EE.Count} edge/edge runs, {aNbNear} within 1e-8 on a circle, the rest identical");
        Report(theCase, aMismatches, aCase.EE.Count, "edge/edge runs");
    }

    /// <summary>
    /// Each edge/face pair with a fresh context, then all the case's pairs with one context in the recorded order (as a
    /// serial pave filler runs them), in reverse order and shuffled: every run gives native's fresh-context result
    /// (decision 753).
    /// </summary>
    [Theory]
    [MemberData(nameof(CaseNames), MemberType = typeof(EdgeIntersectorRecordings))]
    public void EdgeFace_GivesNativeCommonParts_WithFreshAndReusedContexts(string theCase)
    {
        // A sample exactly on its target is a root now (decision 2423), which moves one run (pinned below)
        using IDisposable aNative = global::Kerf.Engine.Numerics.NativeSampledRoots.Scope();
        Case aCase = Cases[theCase];
        List<string> aMismatches = [];
        List<int> anOrder = [.. Enumerable.Range(0, aCase.EF.Count)];
        string[] aFresh = new string[aCase.EF.Count];
        int aNbNear = 0;
        foreach (int k in anOrder)
        {
            EFRun aRun = aCase.EF[k];
            aFresh[k] = RunEF(Edge(aCase, aCase.EA, aRun.I), Face(aCase, aRun.J), new IntersectionContext());
            int aNbPinned = 0;
            bool isPinned = Pinned.TryGetValue((theCase, aRun.I, aRun.J), out string? aPinned) && aFresh[k] == aPinned
                            && Agrees(aRun.Native, aFresh[k], 1.0e-12, ref aNbPinned);
            if (!isPinned && !Agrees(aRun.Native, aFresh[k], IsCircle(Edge(aCase, aCase.EA, aRun.I)), ref aNbNear))
            {
                aMismatches.Add($"EF {aRun.I} {aRun.J} L{(aRun.Localized ? 1 : 0)} {new EdgeCurveAdaptor(Edge(aCase, aCase.EA, aRun.I)).GetType()} {new FaceSurfaceAdaptor(Face(aCase, aRun.J)).GetType()}\n  native {aRun.Native}\n  port   {aFresh[k]}");
            }
        }
        theOutput.WriteLine($"{theCase}: {aCase.EF.Count} edge/face runs, {aNbNear} within 1e-8 on a circle, the rest identical");
        Report(theCase, aMismatches, aCase.EF.Count, "edge/face runs (fresh context)");

        Random aRnd = new(6601);
        // The reverse and shuffled orders where the intersector caches boxes in the context (localised faces).
        List<int>[] anOrders = aCase.EF.Any(r => r.Localized)
                                 ? [anOrder, [.. Enumerable.Reverse(anOrder)], [.. anOrder.OrderBy(_ => aRnd.Next())]]
                                 : [anOrder];
        foreach (List<int> aSequence in anOrders)
        {
            IntersectionContext aCtx = new();
            foreach (int k in aSequence)
            {
                EFRun aRun = aCase.EF[k];
                string aShared = RunEF(Edge(aCase, aCase.EA, aRun.I), Face(aCase, aRun.J), aCtx);
                if (aShared != aFresh[k])
                {
                    aMismatches.Add($"EF {aRun.I} {aRun.J} reused context\n  fresh  {aFresh[k]}\n  reused {aShared}");
                }
            }
        }
        Report(theCase, aMismatches, anOrders.Length * aCase.EF.Count, "edge/face runs with a reused context");
    }
}
