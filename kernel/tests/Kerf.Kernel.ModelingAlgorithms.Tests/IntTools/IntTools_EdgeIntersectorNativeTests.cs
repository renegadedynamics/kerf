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
        // shell1-self edge/face runs with a reused context: EF 163 86 L1 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["B310721A4601A189"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 163 86 L1 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve BSplineSurface: as with a fresh context (lane EXT's nearer feet)
        ["3F9E25103A4BF5A1"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve BSplineSurface",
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
        // shell1-self edge/face runs (fresh context): EF 163 86 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["2CFEDDFBB2A2B797"] = "lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 163 86 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // wing-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["A657F7EDEAF80FBD"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // wing-self edge/face runs (fresh context): EF 16 3 L0 BSplineCurve BSplineSurface: an edge end that touches the face (or a part that now reaches the edge's end), seen with the point/surface
        // extrema's nearest foot where native's ended further
        ["E4C4C1849924E51B"] = "lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 16 3 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere native 1 0 4001d435abf52581 0 port
        // bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus native 1 0 401abc39448b548e 0 port 1 0
        // bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus native 1 0 3fc73c1b0b1b1382 0 port 1 0
        // bottle-self edge/face runs with a reused context: EF 12 8 L0 Line Torus native 1 0 3e8421f65600009f 0 port 1 0
        // 7fefffffffffffff 0
        ["7EB68EF1E3259B49"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs with a reused context: EF 12 8 L0 Line Torus",
        // bottle-self edge/face runs with a reused context: EF 87 42 L0 Line Torus native 1 0 3d1768ce6d3c11e0 0 port 1 0
        // 3d496c993f2ddac8 0
        ["81DFFA97FCF80740"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs with a reused context: EF 87 42 L0 Line Torus",
        // crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane native 1 0 400922407f6a3b9a 0
        // crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane native 1 0 4021e1b984cf533b 0
        // crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane native 1 0 4024ded7e661efd8 0
        // crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane native 1 0 4022f3ce2dfdac85 0
        // crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane native 1 0 400896c2ad0b6d20 0
        // ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere native 1 0 4001d435abf52581 0 port 1 0
        // bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus native 1 0 401abc39448b548e 0 port 1 0
        // bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus native 1 0 3fc73c1b0b1b1382 0 port 1 0
        // bottle-self edge/face runs (fresh context): EF 12 8 L0 Line Torus native 1 0 3e8421f65600009f 0 port 1 0
        // 7fefffffffffffff 0
        ["CD6C403F6AE292E9"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs (fresh context): EF 12 8 L0 Line Torus",
        // bottle-self edge/face runs (fresh context): EF 87 42 L0 Line Torus native 1 0 3d1768ce6d3c11e0 0 port 1 0
        // 3d496c993f2ddac8 0
        ["BF24446A9F73AD57"] = "decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-self edge/face runs (fresh context): EF 87 42 L0 Line Torus",
        // crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane native 1 0 400922407f6a3b9a 0 port 1
        // crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane native 1 0 4021e1b984cf533b 0 port 1
        // crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane native 1 0 4024ded7e661efd8 0 port 1
        // crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane native 1 0 4022f3ce2dfdac85 0 port 1
        // crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane native 1 0 400896c2ad0b6d20 0 port 1
        // ball-probes edge/face runs (fresh context): EF 1 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["21E96A837140C407"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 1 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 10 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["98AD9B92AEDF9881"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 10 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["570714CA2EB31EE7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DE32C886E8753B22"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 15 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F2F2C0F59E1F87C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 15 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["82BA0FC093C90DB5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 16 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["61B13CCD29BDC95C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 16 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1B64BD23473974D0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 17 11 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["90F8C4006B92C5C2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 17 11 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 17 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["95B9949D51109ACB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 17 2 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 18 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["21867EC9EF627386"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 18 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 18 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8CA900C9E4E8200A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 18 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 20 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1599133C298BBC6A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 20 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 21 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A58F92E4974D09B6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 21 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1B78D5E58C51134A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 21 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["87984E9135C0FD18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 21 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 23 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BC2C0488A988AB0E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 23 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 11 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["76A4AD61563279AA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D17F95B118A1341E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["98A2A8CF7F5EAE0C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["787B20FD0BB03E0F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 24 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A56F2169F7A7F7F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 24 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["E3D170A5C336B8B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 26 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["447F004D820D85DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 26 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 26 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AA1BBC1F29561B63"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 26 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DE15584512E32932"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 27 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["273D62A7013B5892"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 27 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 27 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["3E7DC966A0F1A803"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 27 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 28 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D195CF456EA66884"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 28 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 28 4 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3E38160880430781"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 28 4 L0 Line Torus",
        // ball-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["708D131BAED14187"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 29 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["56D8EAF7287881DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 29 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 3 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3B3656C7A7890003"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 3 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 30 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8D49671C0436CCD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 30 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 30 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1848FFE3C7CBC3E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 30 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 30 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B68F5B7714BF8E93"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 30 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A2AE1E2708446451"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 32 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["832513CBFC2BBB84"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 32 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 33 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["54C7195543886A01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 33 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 33 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B83347A58B5EB36F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 33 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 33 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8276DDB17EB4FFFA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 33 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 36 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["01981A650A2A784B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 36 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 36 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5C35D107D2793D04"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 36 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 38 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E5E461A75FD4BF91"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 38 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 39 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6B155D6125A18A54"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 39 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 39 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["30A54761B4988787"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 39 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 39 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["2ECE737CBCB7348C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 39 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 4 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1CD39B02220DCADD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 4 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 41 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["773B6C6D84646B13"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 41 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 42 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["7458EA4523EE2BA4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 42 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 44 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5B71485B0A7F3169"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 44 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 44 15 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7D425CB92C97749A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 44 15 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 45 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5856593A9F012FD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 45 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 45 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1742658F573E2204"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 45 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 47 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1E267C4B70CC87EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 47 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 47 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6F214198A9462A68"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 47 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 48 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E26F905C5A69A7DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 48 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 50 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["852B64B71B155018"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 50 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9793715A862FDD05"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 53 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["03209723E1185B2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 53 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 54 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AED947EC6DFBBE8D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 54 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 54 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8CF7B4BE6585BF4C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 54 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 54 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5D4D3ADD18D87265"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 54 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5D6D0A608C8BBF63"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 57 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1E408AE88668AB27"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 57 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["D9EB0098698AE5E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 59 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E65AAC2E07B2E54A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 59 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 6 15 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["71FAE029E7E8FA62"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 6 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 6 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CDECEAA77C9F8652"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 6 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 60 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CE39C07448EE4C0C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0C0ABACF9647E14C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 60 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["17825F699482CE24"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 60 6 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["514ED43D501619BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 6 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 7 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["21D525874B082C39"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 7 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 8 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9AE41072708E1AB8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 8 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 8 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["76C187EB26F42628"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 8 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 8 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5A53DFBD695D1059"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 8 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 9 11 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["025BACF8955F6456"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 9 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 9 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6A6565052894AD82"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 9 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 23 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C1604BB8E2F65ED5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 23 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 23 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["608DC76B9595018A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 23 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 23 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["F808CBEBD513F19B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 23 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 25 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["08D0035EDE48F81F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 25 2 L0 Circle Torus",
        // ball-shift edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["70324201FC0ECC4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 27 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B0CE12B563C71086"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 27 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 28 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["F3A3021A7D9E00B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 28 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 28 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4E1D3E582FA1D584"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 28 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 28 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["AD662DF7F2625359"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 28 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 29 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["067926713955CB85"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 29 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 29 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FA98F3C7DD40282A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 29 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 30 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C50139DF6EEE1A3C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 30 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["609A8F3AB080E7C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 30 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A0565A32E1F64E77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 30 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["96AA36D59CCF9271"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 31 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["397F6B7A078E9E4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 31 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 33 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E4FAC36044C45EF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 33 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 33 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["132B1E7343B0658F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 33 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 33 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["0F7F8190036F12C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 33 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 34 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["A3806E56E61BFDA1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 34 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6FA45DDA488DB684"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 34 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AF5F63D74486BF68"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 34 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["A0254EA5CAE34461"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["54A1A9F9EC7244C6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["01BB9222150CE61C"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2686, boxes past a B-spline's knots (21f26b033): ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 37 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["17E3A3A88D085687"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 37 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 37 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8532316C961C5911"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 37 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 38 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["1219D02A4C5FA5A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 38 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 38 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["F9BA02F016D1EBE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 38 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["869E060C1429ADFD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 39 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["BE2858DE57390A60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 39 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 40 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["FA0B7D60A9B3B4F1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 40 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 40 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["4EEB79C9C0AEBB46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 40 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 41 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["448AEB01967B4263"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 41 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 42 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C22312363466FB4C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 42 2 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 10 2 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3EF3E051B6362F6C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 10 2 L0 Line BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4C7768911AD10174"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus",
        // bottle-probes edge/face runs (fresh context): EF 12 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6EA4FEE1921C3200"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 12 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C0D9CEFCC244CCF6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 12 49 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A6DFA5B87A18DA16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 12 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["75CCCAED97D5C74F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["114DDA8AB0C8FBCA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9C76D48340EAB870"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 15 24 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AF6C67ED6C8A73B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 24 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 15 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["94608B309111F7B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 15 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2B6DA1129ED1C0A4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 5 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 15 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["4243FC761A652765"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 15 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F83A883E0E02A5E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8E67253F45E87872"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 17 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5D68BF73557BEC7B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 11 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 17 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EEF6F9DA1F5C77A0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 17 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["88A5770329442D5B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 17 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["2F9E221D5F0720EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 45 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 18 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["862E9F5CEA838A92"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 18 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 2 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["9EA1F686D7A5C9A0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 2 59 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["185049FF8E09198F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 21 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EF70F16EC5126936"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 21 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["813E3F12B7B1C244"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 21 42 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5396BFF31EEF36DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 21 48 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F0836576BAF7C9FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 21 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4EEABB6608D3482F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 21 67 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["9853F502D51F9B23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 67 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 21 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DE85671C03D19684"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 12 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DB85FA677D90DEAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["79F5CFDE9D85EED2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 24 23 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["555BA59957155164"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 24 31 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A50D001BC4B719E1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 31 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 34 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F8868D0D0E773F60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 34 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 38 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B9582ABB706EE9B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 38 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 24 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1563A99AFEBDD248"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 24 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E113952AA7DA39E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 24 50 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["1628A40D0681603D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 24 55 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["56DA8AD5EA7B0DFD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 24 63 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8D6A37CCC26EFD1A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 63 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 66 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1EAF5FFB103398AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 66 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8577BE8960671B61"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9B3F412FCFFFA45A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 51 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2E414C6AC59510E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 51 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 27 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["552281BF09EE8D41"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["22E2E68083B09429"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 70 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7CED229FD746404C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 29 2 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["76E0C2F85905D005"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 29 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 29 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C06F231E0BE35FF7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 29 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 3 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["64E740F1D7677193"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 3 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 30 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E2C5D15F3325C439"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["23EFC6848623B580"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 30 27 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["8717540AFEDB903B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 27 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AA6201C77C54B896"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4C8F3E6C78F7E69E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 30 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CB1624264F4F31A3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 30 48 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["58E712E7E9D658EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 30 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["1784EF98C8379928"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 30 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4C269B7A8878D3A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["39497E22243B1615"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0BC991BABE0E81A8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["301D92B18CB396EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus",
        // bottle-probes edge/face runs (fresh context): EF 31 4 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7A72641F01E71864"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 31 4 L0 Line BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 33 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B4B970DE2A887706"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 33 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 33 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["03B9F217106AD132"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 33 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 33 65 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["12C6436DC865F078"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 33 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 35 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EA3724B8B301DC6D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 35 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 35 32 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C255B5BD66323B44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 35 32 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 35 64 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5BDBA8C0E102E4A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 35 64 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 36 21 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["51703B676984912A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 36 21 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 36 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5D940A4CF5DA7CC8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 36 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 38 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["0BE50AB57A07A537"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 38 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 38 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C6538BEC6BFA6CEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 38 8 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 39 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C82CABBF859D49AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C9A4B46D93783B6D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 39 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["425425AF0471B826"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 19 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7839D618A92D4991"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 19 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E34AB373A1413D4E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F0E963A155659DAB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 39 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["BDC148EF4AD83B23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E6A618DA95D3A0FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 50 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C90B9E0E702D355D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 55 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["380449B538233939"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["32BAC7196C1B985F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 41 42 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5E204F18C270AC7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 41 42 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 41 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["D9B712246FF57032"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 41 8 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 42 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6E9EDC2175EA1DED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 42 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 42 57 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6E8710BEAAAAB6C5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 42 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 44 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["01D1052F6765E36F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 44 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 44 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["2880DD7F137CAFCA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 44 45 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 45 12 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["937B1F6CBB8FABA3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B77C202E5134669F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9E1FB105296AC2AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 45 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C0CEC76F02B2E379"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7D0B741F94215A65"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 40 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["D2BFD3F3A50CAE53"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 40 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["831EF283D32B17E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 45 50 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["BD010F0E0966C27B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 60 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2411D8ADB89712FF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 65 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1D90B43F1FD8468E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 71 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["69D0011283EBEEA9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 71 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 8 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["0395801707DEAA8F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 8 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 47 2 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C2A85693BA8E9E11"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 47 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 47 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["9C569CEAB45B1786"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 47 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 47 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["24A0C31013B81CDE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 47 45 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 48 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7C5FCC636D9E7F67"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 48 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E555DE543A33BEE8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 48 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DDE5B1355A0B607B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 48 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E741905007D1DF30"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 50 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4C4F25785534970F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 50 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 50 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CE97D3ABCDE9D54A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 50 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 51 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["195512576F485568"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 13 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["63053A62DB8685CB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 13 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B7A5670EE3410CCA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B90DC0ECE0144805"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["71EC12905EA5CFDC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A14C2D1BC36114BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["26FD7AC806F3FC75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A8D59550060CCDE2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 51 49 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["933B9A34FE874EBB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A03868F7C7890923"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D1E68892210FAD88"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0B71387BC2D99C16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 70 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["CA2CA089194DE119"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 53 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["93346365CE7CA00A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 53 59 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 54 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8EBE1FBB0CC87C1F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 15 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 54 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1EA7433628C2A423"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 54 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7EA8AACC7C95389B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 54 57 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["560662B6627FDC5A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 54 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["EB2E00AC3E40A24B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["59374DCA64AFD777"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 57 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["6D9B7DE23E073B94"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 57 53 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FDD4D9ED72C925B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 53 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 57 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E56DBF99397024F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 57 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["28B7ED9B8B636BC7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 57 69 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["71E3CEDFDBD545F3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 59 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BED73CE781FC7478"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 59 59 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 59 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["6B8CA412C94370FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 59 8 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 6 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A531668C9F5CD9B2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 6 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["89F30F7B064F8C68"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 6 56 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CF6BA9EA239B1533"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 56 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 6 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BA4181D043BD8FE4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 6 69 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B4C10970F8B78953"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 60 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E580CED98D53F9F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["17EC376EBC792065"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 60 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["25FD4B1DDA99589F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D6E9C267FF5D474C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 37 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 60 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["40991A37D154EC6E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 60 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["ACABDE4B34B12E24"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 60 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["0562975FE876AEA2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 60 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["FAC51AD67F8F5197"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5691FF3F0A371E1E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["72340B42D4BBA8C2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 8 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3C09894660CBADE9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 8 11 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 9 10 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["03F04E1DF890EFA7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 10 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7265DFBA3C583BAC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["86542BEA04746EAB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5436B6C5D556C9E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["429137E43DC0C173"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 42 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["455567BBED09115D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EE61216724E488EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 9 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["30E39313D668865D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 55 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7013391470D7F325"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 60 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5F18899434E375B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["3BDE338A848D7BB7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 7 L0 BSplineCurve Cylinder",
        // bottle-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["69E22A24D1E89469"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs (fresh context): EF 13 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A32B9C32773D1BE1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 13 24 L0 Circle Torus",
        // bottle-self edge/face runs (fresh context): EF 18 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FEED6A312CCAD995"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 18 2 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs (fresh context): EF 62 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3184B857753CA09C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 62 11 L0 Circle Torus",
        // bottle-self edge/face runs (fresh context): EF 85 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["02F69ADF14A50E69"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 85 24 L0 Circle Torus",
        // bottle-shift edge/face runs (fresh context): EF 10 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["38B5714EEA74DB66"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 10 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 10 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5C19FBEC5471844C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 10 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 18 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["293DDCE0E2689BC4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 18 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 18 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["564040A2E34D7C29"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 18 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 6 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AFD41C51132E8CEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 6 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 6 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["68272CA6499ADED6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 6 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 8 54 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5912425B66DDD512"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 8 54 L0 BSplineCurve Cylinder",
        // bottle-shift edge/face runs (fresh context): EF 9 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["538E46B52B67B30F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 9 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["CB6170378A8E3498"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus",
        // crankarm-probes edge/face runs (fresh context): EF 1 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["69DDA6B4233581B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 1 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 11 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CA10286CFD5BC912"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 11 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AA7C7F8AEB1B7E48"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0E07A3988311E196"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 12 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["280CDCB6C786F3CF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 12 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["88DB2198918952BA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["88A8E9F887A0D467"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 51 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B065BAE0E479C5DF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 51 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 12 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A82367DC6CC64D9B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 13 14 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A46C0A5E19996CDD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 13 14 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 13 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9612FDFE8A53E622"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 13 20 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 14 17 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B150A7A0CD09372B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 14 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 15 11 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2D145B82442A1C3A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 15 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BB5297A90581E52A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 16 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 15 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C4F0972331A1BE47"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 15 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0DAD25089824CBDF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AC0BCEE4D15B9BC8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 17 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["514F2B7EDA496C1D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 17 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 18 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D5086D97F15E48AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4EC45CA70A5F2745"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["BB10DC96C6F578CE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F05110829643DCC5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 18 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F098DD9718CE74F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 19 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["22F108D8C177DDE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 19 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 2 40 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["804DE9D8E7EB7D46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 2 40 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 20 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EBDADB896337EEEA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 20 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 20 22 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["23921CF490610F24"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 20 22 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["56B2B11E5978C9F1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 21 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8E02FB827F97A109"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 21 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8056CE460F286C52"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 21 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["412AA3C6B8913050"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 23 20 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["774F3C982980F1F7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 23 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["46D81404760A8462"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 24 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5E0CEA786D6A6C63"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 24 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FEAC347718B23B88"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 24 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B5A2EA003DBA8246"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 24 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["854BD3ACDF917AE8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 25 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6EC4637141F99185"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 25 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 25 40 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E1958DCD8CE30BF6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 25 40 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 25 45 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9D224E8CAD029B3B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 25 45 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 26 46 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["501F23D458B3CA3F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 26 46 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["DE68293592AFF2F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EDEA97654D206649"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["338C27897E56D36C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5ABFED2481D19C77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["832510A5B0A0BD4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 27 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B8317231C48FF513"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7105296BE231F148"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1C03B56C73304CB2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["36429485A4FB09A0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 29 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["17C53AF1641186D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 29 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 29 43 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["38B9FADC7DBEBAC8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 29 43 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 3 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8EC9F0A9EBD9B4E6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 3 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["21414E5EDEA30D4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 3 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["41520A6754AA7FB8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 3 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7C9401AF5583CC90"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 3 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["546098AF602000CE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 3 40 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F9DC6F3EDF0B6E3F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 40 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 3 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C55A4C869F199E16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 3 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["63BB69F8F2AB9EDE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 30 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C1D0612A8321C44F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 30 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B74CCCB5F27253D5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 30 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["821EFCB26D9AC22E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 30 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["141FDB6C7AE31206"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 30 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["72DD2FD3CC5D1583"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9B04B4D87BC2A97F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 32 20 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E7296599A3C82C39"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 32 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9A2173D4D6DF0692"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 32 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["52BB7BC21F4F1FD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 33 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["AC3DEDFD9003917A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 33 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["75C7499CAC73F2BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 33 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["199948E78409F139"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 33 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 33 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5401AD571FD96B57"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 33 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["428DAD10CF6AB58D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 33 49 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EA64C536A6E1A261"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 34 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["5B2E31EFB29F7535"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 34 43 L0 Line Cone",
        // crankarm-probes edge/face runs (fresh context): EF 35 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF51A026EDB2AB5E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 35 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D425D0A9CEC56B58"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 36 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A992D385FD7B7EF6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 36 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["AABBA5070B2A37C4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 36 32 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["EF6DB9C268518174"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 36 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["08766547C5E08E43"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 38 47 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["87ED141CC511622C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 38 47 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 38 52 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["FBA7D7EA708CF0FF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 38 52 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["3A1008F454BC4A66"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 39 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D0B3090B83480790"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 39 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D31E4B0F1CCD73E6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 39 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["BE0E846E2C5F26B0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 39 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6D03353921975D3E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E6E0C81E2784A770"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["786C655C8FD6E90E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A685D2A69D2BF65F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C20EA057C2848845"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 5 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 39 52 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0F57990506FD7A98"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 52 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 4 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8137B510D9C41153"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 4 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 41 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A690EF3531F49A9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 41 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 42 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A68E788D0DE0DA3E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 42 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0375A47664F3F2A0"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 42 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9FD3D5525E395D3E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 42 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 42 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["239DBA025DC0C5DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 42 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 44 36 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EC33B957BD6979D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 44 36 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 44 52 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9B047C63E9D66673"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 44 52 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 45 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["9D6A83CF4A0F1650"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1E99876B89422EDB"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2C8DAB734A3BBE45"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 32 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4F9AC4CFC8BFC5FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["697326DF104929EE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B09E1340508C4E29"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 45 49 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["30E336B755BF15C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 47 17 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["037ED1A32ECAD4D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 47 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 48 11 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EC2EF20F049C5FE9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 48 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 48 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4B9A0AB80E03CD46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 48 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 48 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8F2CE0F0C3BB80F3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 48 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 49 17 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F653E4F3ADACB9E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 49 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 49 39 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0AFB142FE1F9ACEA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 49 39 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 49 47 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["84C542BB5FCA82A7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 49 47 L0 Line Cone",
        // crankarm-probes edge/face runs (fresh context): EF 5 41 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6C18667D75F2AEB0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 5 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 50 31 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CE6EF132247AC696"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 50 31 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 50 41 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["256D2DB22A8D2102"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 50 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B8358182115A68A8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 51 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E0BBA6E98988353E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 51 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B188B4FE26FA5A44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DC97A8030D8D20A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5F0CD4080C98C423"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["742AEAAA2489CD86"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 54 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E778059B2BD028AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 54 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C2750A76A9160164"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 54 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["90E94F6E1B88C11B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 54 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9DA6391D9C22F23B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 54 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6D7F768F22367A15"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 54 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["12691ED44C794D96"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 54 50 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A1E481312FA5EF2F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 54 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AF784BCA3878DFA3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 56 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B53E0639DC097F43"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 56 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["763DC1DF19C73C9B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7BF2ADE88749D902"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["51ADD41AC73D245C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 57 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["485B3CEB017500B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C0B7C7997DA81E4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D726D9CB61978B5B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C549A33797E0036E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 6 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["32C31E34101E2FD7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 6 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["61A1DD6BFDACE292"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 6 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["548513C60A254840"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 6 4 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6C7D58D3291EC39E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 4 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 6 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["69EC577AB6BBBAC6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2C29DF6D1D455D5B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7515085843914A5A"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5CBDADEBFC53D22A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 60 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C4785895A67D3B0E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1C7645923A88F170"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9F9601325D28550F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B0B56B6D766226DE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 17 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C254BFA2BCF1CB07"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 36 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DE1CD75D61DB1424"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 36 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 46 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A44EAAEC52FB01DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 46 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["03264ADCDBEB5733"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 51 L0 Line Cone",
        // crankarm-probes edge/face runs (fresh context): EF 8 14 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["208B168ECFABB13E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 8 14 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 8 45 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B09DB244164BCBA3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 8 45 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 8 51 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["47DD48486F0A8B74"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 8 51 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["943F67A07BF2EAD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 9 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D330AE41D79E8294"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 9 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6FFDBAE653AD57FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 24 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["DF675BD7A1E8E088"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 9 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["67CA6AC7F25511D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C3A7FF39B0702A86"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 9 50 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1B838B753E8F1F34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 9 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CA96A15DDA6A9871"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 9 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 101 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3A8B3F55519ABCC7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 101 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 101 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["77BBEE2847D0213F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 101 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 102 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F8DAB00EA2F3C90C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 102 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 103 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["02FE3C82F321FFDC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 103 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 108 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9D8FF9BFDB25AF16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 108 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B4D91E4A45149346"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 108 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["36643D62FBE3EA34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 108 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FEABFF4B3A619393"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 36 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 110 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["620EC8AF17B01AE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 110 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 110 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["21DAA97EE2B6EFEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 110 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 110 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9ECD78EEC0C9CC44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 110 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 112 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["11A388AE10AD2CE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 112 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 112 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AF91AC045B814D7E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 112 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 115 45 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B3539F9CDFCD0474"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 115 45 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 116 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["5E378FC8E8974F49"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 116 44 L0 BSplineCurve Cone",
        // crankarm-shift edge/face runs (fresh context): EF 117 36 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["ED6771713B9DF6EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 117 36 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 118 33 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F1057248F5DB71A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 118 33 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 119 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["674F4925A9BD6144"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 119 13 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 119 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8FE9BCB7A09F4FEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 119 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 119 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A7E94DC19470F0AA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 119 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 121 3 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5548A7F005971B4A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 121 3 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 129 31 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7B98833F37EC0400"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 129 31 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 129 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6DCFF92F67360C2E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 129 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 131 44 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F122C5EC49149CD1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 131 44 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 134 31 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AA99BCC5ECCEE83B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 134 31 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 135 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["51F7CAD7B1049210"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 135 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 135 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FB2AC426465EDC0B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 135 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 15 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DDFDB28AFCE8200A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 15 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 16 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CA99CD458DD6C2DF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 16 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E67E70A9004582A4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 18 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F93228DF92F3F3AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 18 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 19 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8F3E7D1590CB873F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 19 38 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 3 42 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0FF512A5047B69AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 42 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 3 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C1AC0C5E7F35CE29"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 43 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 3 45 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9C7D605C268B3D46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 45 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 3 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["33C3F48AB6CD6094"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 51 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 3 52 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["578DD491362D872C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 52 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 40 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A7C64F62E338C743"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 40 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 40 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CAF80ED3447ED4E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 40 26 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 44 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["29135997BD1F117C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 44 13 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["52C6899123AD1CDD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 46 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F28FA56030F54589"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 46 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 47 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AAE1CD7F6FA21A55"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 47 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 48 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["53169DC638EDAE9E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 48 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 49 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["495A925FBB0D7F67"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 49 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 5 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["233FAA3442F0B404"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 5 43 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 5 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0A7C75DDD3018876"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 5 51 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 5 52 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B87EF41C04E40F14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 5 52 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 50 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["67ADEC31FFD567E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 50 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 50 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6A3126DC74B3D0F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 50 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 52 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F2F65F9519A14032"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 52 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 55 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CE4141D3E9F00842"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 55 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 55 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F4620E87664A94EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 55 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 56 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FC40AF8FB8E38381"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 56 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 56 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["12AE73DD29BCC39C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 56 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 57 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EF96AAA010EB6A40"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 57 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 60 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DA71137F4CDC6FF4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 60 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 62 7 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A5A84A715F062B63"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 62 7 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 79 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["544DC699F6B827A7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 79 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 80 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D4B327AAC951B17F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 80 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 80 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["22252DF14104D4AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 80 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 81 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["9BD46D2205A65EC9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 81 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 81 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["984AF90A70D5F143"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 81 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 86 15 L0 Ellipse Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["209D46F85C877B2D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 86 15 L0 Ellipse Plane",
        // crankarm-shift edge/face runs (fresh context): EF 88 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["BE63D753E20E7570"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 88 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 89 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D4A144477C45AD37"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 89 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 89 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5EA8D7FE567B138C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 89 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 91 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5EC6DEF3813E3793"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 91 17 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 102 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF4BCF75CABB1037"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 102 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 103 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B060A000B829BF6C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 103 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["504ABF9AE63B98B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 2 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["225C4F520DF246F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 4 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["62B72FB36FB33539"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0661C6DA52B6E229"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 19 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["93166D655F4B4F91"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 19 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 19 44 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["155BB965B180BC7B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 19 44 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 21 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1495899A4E20D4BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 21 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 23 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["84387EDBC1768E2B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 23 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 24 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["288BD3DFCD9608D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 24 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 41 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FC1E6B55087A2294"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 41 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 44 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["97D58A0F4E616495"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 44 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 45 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AF26CC5436FE80CC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 45 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 46 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9781A718D002BA29"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 46 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 83 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["10F3C3A19339F3E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 83 13 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 84 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B865FAC4E1B4BB47"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 84 39 L0 BSplineCurve BSplineSurface",
        // pumpnut-shift edge/face runs (fresh context): EF 16 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["00B8DB36F7DBB040"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 16 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 16 13 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["006D82A6293447BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 16 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 16 6 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8D73F12A138E9479"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 16 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 27 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["1A593047B7C04F01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 27 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 30 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8D2EE87A12E613F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 30 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 30 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D33C230A313F2A4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 30 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 30 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9794E5794BC8FFD5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 30 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 31 17 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["12F3C39DDF5DFD9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 31 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 31 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["94D4CB746F9457B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 31 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 31 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["16DC70136E58815E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 31 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 17 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A80B60BE2EDF4EDD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 20 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BBB85E7BF0479959"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 20 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2BCAADB921C05239"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 6 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["952CBB5E3A904148"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 6 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 39 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1D8437602C5A5A80"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 39 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 39 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["610B7BC2587406FF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 39 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 40 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["6436A5ED62BF781F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 40 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 41 14 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8C92E0FB2E54B61A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 41 14 L0 Line Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 41 2 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["96B9A9E2544B4EED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 41 2 L0 Line Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 42 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C3F96D9A25B41356"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 42 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 42 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0F57D8C371A6F29F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 42 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 42 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E4DD1B9F389D9003"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 42 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 43 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["63351A7CCF7B1014"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 43 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E48B90979D2CB8F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 43 23 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9462A8A6741ADA64"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 23 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 43 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["409170BA69F1795C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 45 21 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["AB6D895B4E1CD6D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 45 21 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 45 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["169EE44A90602E77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 45 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 46 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A48E6B0665706666"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 46 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 46 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B7A528E64771BE4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 46 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 48 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["624B69FCAA31734B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 48 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 49 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A6427400A814754F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 49 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 49 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F63C315FFD654052"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 49 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BA8D7B7A6E6F41B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F0EB9F161CF99074"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7821217EFCACF356"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 51 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["23463C490B9721D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 52 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["6A675D7CD9D25547"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 52 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B358FE8297744A76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 52 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["FE2EE24F79D1E409"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 52 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["6EB14658FC4EF9BE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 53 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4A4E8C3C4F7B1F3B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 53 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["44DFA667902DCD2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 53 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B4F8168FE0D26BFA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 53 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BECE029364EEB63F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 53 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D12F805BC49BA6DE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 55 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D8DD3FE421DC1930"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 55 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 55 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2E600E1AE55ED5B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 55 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 55 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["681F67650A48A840"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 55 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 57 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["84FF2C0BF02684C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 57 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 57 20 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["EFFD91075033722E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 57 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 57 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["81F797DADD5A7964"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 57 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 57 6 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["941193EB8DEAEFB1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 57 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 58 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F2A6AB99F2E43537"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 58 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["950A6562663A8F65"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 13 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["247B2E87101593C3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["FC231678F7E6D414"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 20 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E784223D93487FEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BC10D896914F5BAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 23 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["3973D3C3A22C4311"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 6 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["6FD5F49FD7555A36"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 62 20 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["5C1194E5B19CFBA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 62 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 63 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A2CB7137B632D023"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 63 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 64 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C43D11506EE8AD8C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 64 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 64 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["7F52CAA62C6C55B8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 64 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 65 23 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["FFA595E8CA5FAC58"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 65 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 65 24 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["528268CE9B2FD96E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 65 24 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 66 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["76AF67546D812F6D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 66 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 66 24 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["961645C2CDC60D78"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 66 24 L0 Circle Cone",
        // shell1-self edge/face runs (fresh context): EF 106 39 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A68E2F7AA9680A7D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 106 39 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 111 40 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AEAF9BD43280660C"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 111 40 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 135 55 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E271A862D697298F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 135 55 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 201 59 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["444519F1DB937D8E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 201 59 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FD98782E21E57065"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 214 95 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["039E7868F634D7A4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 214 95 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 47 21 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E1C048F82B74D51A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 47 21 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 90 38 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B2630295B8F91E8E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 90 38 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 94 30 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D92F589B03F7A9C3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 94 30 L1 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 1 7 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C96DC3C3BCE64BB8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 1 7 L0 Circle BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 12 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["36BECB0F2FB444F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 12 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 12 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2E905D2462406588"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 12 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 15 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["59524959BEC35769"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 15 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["76D44EA6DA5778B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["5DB2B426B0FAEE23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 2 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["26CF14A70B9B04E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 2 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 5 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7B98864E692D1C89"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 5 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["57A1E8DE0CAAE56E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 6 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F6B9C0D2B1BC6FB7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 6 7 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8CA75E0476F45FC8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AE0063D031F871DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 12 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D15CCB7172E06DA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 12 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A11309CD959AF440"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 14 1 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EDFF22E89CABDCAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 14 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A60DC3560BBBE347"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["60F2C97806A0E646"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 4 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["63D7FF024C690192"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 4 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 8 1 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0B11BCD0F5DE6F0D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 8 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A0FF3E3C4B0CDFD1"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 1 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A2901C5B1F53C02F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 1 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A15873C45B8E180F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9A5B00F440A2F3C2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 7 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8E3E16EC5DE4246A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 7 2 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 1 12 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C4FD2D5444764C29"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 1 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 10 12 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["18E9E65307FD8580"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 10 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["12A2A710C4201907"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F2FEDECD389B121D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 15 4 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["0EFEEAFC969CBE3D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 15 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["35A30734BE04901C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 16 13 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1E11B78DAE2DF61F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 16 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EA94866CFB23468D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 17 11 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["FDB6AFB7B1F35A49"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 17 11 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 17 2 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["5F44E6660708EFCB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 17 2 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 18 1 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F3F83EB3A4FB3BD4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 18 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 18 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["96B20C303AAAC0D0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 18 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 20 4 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["055CC790766C2964"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 20 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 21 1 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["984995504C8B2F22"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 21 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D00649C0F5FE040D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 21 4 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["BDB7E167CBA94DD5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 21 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 23 12 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["31B2BE8EF7A1E605"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 23 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 11 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7F609DF3FAC262F9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D165B23C42BC8CDA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["029777CD7534091D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 2 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["82FCE535760F9CD2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 24 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2965B688FF0452E7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 24 8 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BE0A83A21E3A920F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 26 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["988A6335EBF1B143"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 26 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 26 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CFDE61A6443AF461"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 26 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DFC2EE719C822204"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 27 2 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["D46E0239BE2A8C3C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 27 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 27 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["E5F8D4786B1B6C8A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 27 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 28 16 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AA99556B534C8A2D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 28 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 28 4 L0 Line Torus: as with a fresh context (lane GCS's nearer pairs)
        ["F63A2AF0E065210E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 28 4 L0 Line Torus",
        // ball-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2DE1C82854806C94"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 29 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["6E122CA489CC524B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 29 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 3 12 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E7FA3DC88140C245"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 3 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 30 12 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B9733905B8795869"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 30 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 30 2 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["21775D9204C5D961"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 30 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 30 8 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BAD892CA2685D079"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 30 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BC3D1DDA3268D1A1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 32 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["9B9C7B4B712AACF1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 32 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 33 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["68C1675170E63040"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 33 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 33 3 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["58726418A45F6312"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 33 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 33 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["1528063C3CC62A0A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 33 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 36 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0E511A834EF344DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 36 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 36 3 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["ACECA61E5480449A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 36 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 38 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["274B06A03FE8E93A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 38 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 39 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0138A4DE8B432AB5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 39 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 39 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CEC39841438E79BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 39 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 39 8 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["8D740599D65CD4C1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 39 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 4 12 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["6B58F62708E04258"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 4 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 41 12 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E2464591D5315DB3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 41 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 42 4 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A1D9F300F1C697E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 42 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 44 12 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["08C1A89E1CC99859"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 44 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 44 15 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2AFD674A66C66C66"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 44 15 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 45 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["9D9D349A375D5BA4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 45 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 45 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2B122B0A049863A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 45 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 47 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D405ED114926E795"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 47 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 47 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2D2F9071CADAF7C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 47 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 48 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1B00C0D7E72EC286"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 48 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 50 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["002B515467A8D6EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 50 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["200C7A1601EBFFB4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 53 4 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["56C059201B3B9F09"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 53 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 54 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2E28150370C20227"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 54 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 54 3 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["D3FA1410091E9AD3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 54 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 54 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["275916CB9D1E9883"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 54 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["AFA400294FBF9434"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 57 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2A039978A8F78D82"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 57 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["F65094DFE807F451"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 59 4 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["220A96A7140AC0FE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 59 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 6 15 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["07BEDFFB74383B7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 6 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 6 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["191528E42EBC77F0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 6 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 60 1 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["33766A35E1B1ED9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["06CF8DD1D3FF7527"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 60 3 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["79171C4CB06DC1D7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 60 6 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["A1EE682D5961AF2E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 6 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 7 13 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B3EAFBD7CAB72084"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 7 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 8 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2901E4FFE540C84A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 8 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 8 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["23390385863D7D98"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 8 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 8 4 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["3E64AF3E67DEB0A5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 8 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 9 11 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B926183C263B29B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 9 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 9 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C9EAAE1A6600E1E3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 9 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 23 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["2DB5409C6A2EA93B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 23 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 23 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B58A4C4F05DE4797"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 23 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 23 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["1544A9D451E2C304"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 23 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 25 2 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["4D7B4059C13AE3E3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 25 2 L0 Circle Torus",
        // ball-shift edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["02715B3329FEE86D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 27 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["76DF35A551B8C670"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 27 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 28 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["784D87FD5BA06271"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 28 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 28 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EE45BDC74E9309A7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 28 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 28 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["04CCA9B8CE93F6A5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 28 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 29 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["DC666A6FD16E9317"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 29 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 29 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["9EC17482E50C8983"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 29 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 30 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["988CBAF5126EE6DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 30 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["AFF8BDD49779C8AB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 30 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["22820B7F421B2CDD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 30 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["C868CD84029FBCBF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 31 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["8E6461E50D71067C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 31 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 33 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["6CB7C82C26FE0982"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 33 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 33 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D6E6A33AF0E6351B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 33 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 33 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["D762A9B8B2169330"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 33 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 34 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["F837D5BAD2B859BC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 34 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["AF8F8F4F0636C6B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 34 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C9EDEE439E95B929"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 34 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["5FD7D7FC6CD25F4E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["74ACC97BAA04E210"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["D94A39D31EB7219E"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2686, boxes past a B-spline's knots (21f26b033): ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 37 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["891E36B56D63A2B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 37 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 37 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["798345BEC389930E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 37 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 38 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["04B073C208CCF13F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 38 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 38 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["A198903C7043AF71"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 38 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["36C52E471F42D94E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 39 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["16B4911AADB050D0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 39 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 40 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["10218F1FD2DCCC56"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 40 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 40 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["981D50371D9294DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 40 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 41 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["AE65179F1E63F3C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 41 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 42 2 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["19E35EA33705F0E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 42 2 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 10 2 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["FAE648DECE2609E1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 10 2 L0 Line BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus: as with a fresh context (lane GCS's nearer pairs)
        ["DF9BB4796B994965"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus",
        // bottle-probes edge/face runs with a reused context: EF 12 16 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["62EF1A292AD74235"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 12 25 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["6FCC08BFB51D12EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 12 49 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["29FBAB9B8F582BB9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 12 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["26A55A02090962C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["8A488E081A209739"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["F9F5957FB70D271F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 15 24 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["7064731093BA09C3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 24 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 15 43 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["EE534E9D54697209"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 15 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["373B76498B59F8D7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 5 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 15 52 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["FA59E91B558884A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 15 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["48FBFCE04A78D59D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["720CE09F647FBB75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 17 11 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["22442AACBF593A99"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 11 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 17 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["995E285ADBDACFF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 17 4 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["77A183BA891A30A3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 17 45 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["1C7FB5D8D178681B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 45 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 18 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["F3714E5656E9C2DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 18 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 2 59 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["2DDB75E494A870A3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 2 59 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["170AAEAE37FC6F64"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 21 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["510E42B75C6B18FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 21 29 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["4E1EE60505365116"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 21 42 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["86D17D1515C3A8F7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 21 48 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["9941B96D1FEDA740"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 21 58 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["02A72C2808871850"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 21 67 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["4944B29DD2B75CED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 67 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 21 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["4945FF3AD84E9704"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 12 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["9EEED05B06CA6BA8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 20 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["C1E5AFB985C1548F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 24 23 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["328B0A65182F5918"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 24 31 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F8C21714587E63AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 31 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 34 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["950F4FEB57B46894"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 34 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 38 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["A97ED811ED6820B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 38 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 24 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["83F9D2F33E96C311"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 24 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["8995B0FA0BE549DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 24 50 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["108D7C6C02FE74A9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 24 55 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["764D355D8C1C3217"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 24 63 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["DB9BB6D594469C13"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 63 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 66 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["5DE9B8CDAA094FC7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 66 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["CECF05269CAD3DC9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["E9FA1D47BBCB424C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 51 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["EFE5403EF665EB1F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 51 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 27 58 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["C6AD3121B10850DC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["40231C58A775C184"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 70 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["930643CFF6500DBB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 29 2 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["264078302F459470"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 29 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 29 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["EB4F2360BE884067"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 29 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 3 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["728DB8A4CCF61ADA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 3 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 30 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["163FA7713E5B48D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 16 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["4E55BFB40B0A3A0F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 30 27 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["31962080A3BBB8C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 27 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 32 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["ED7602B3B9D35965"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["5A8FD2CE444EF982"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 30 43 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["68E08AC38B0E6FE4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 30 48 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B84B6490C85BE8F9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 30 52 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["EDB0E8A8454CEB54"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 30 59 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["72CFC7A365810CA2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 64 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["3D59F0BC82C7EE61"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["3C28079FFE83E4A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus: as with a fresh context (lane GCS's nearer pairs)
        ["2586EAAB40F4214C"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus",
        // bottle-probes edge/face runs with a reused context: EF 31 4 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2422A3047B71E3BE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 31 4 L0 Line BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 33 20 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["31BD6C35985ED629"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 33 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 33 28 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["8432DCD09C96095C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 33 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 33 65 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["30B7591F6ABE7DE4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 33 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 35 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["F46DAC859F2739F1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 35 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 35 32 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["1348174105869A4D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 35 32 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 35 64 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["87B284F8C183DCE0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 35 64 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 36 21 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["FC80193621F2AD95"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 36 21 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 36 59 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["7F6AA36F240B5537"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 36 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 38 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A1B8BDAF7E5ED7AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 38 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 38 8 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["784DDF9A718C9E17"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 38 8 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 39 1 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["749021FB2704D71C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["BCAE30FC76340F7F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 39 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["DD8646883A97BD4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 19 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["AF264C4624A41D7B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 19 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 33 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["B281B41544A2F15B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E13A41A5F65F1E7F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 39 43 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["E26D6AC4FA3DEA88"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["BCB6CF88A1373525"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 50 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["537A98C814482682"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 55 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["80E007E82C2054B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F917EC8DAA68E288"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 41 42 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["B9D93807796E117D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 41 42 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 41 8 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["8CEEF12EA85975C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 41 8 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 42 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["A382AC24D3986DC5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 42 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 42 57 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D231C0FCBBD29350"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 42 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 44 4 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["71DB05624F50E371"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 44 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 44 45 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["7B11465A07807324"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 44 45 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 45 12 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["A3C0D6B54B2BBE35"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BF4653CADFC0E676"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AC3F25C550A67326"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 45 28 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["BDA43400D8A811D6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 33 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["C0BA5667D2AE4B5D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 40 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["D61A5915351880EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 40 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["05A490EC6E1C3245"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 45 50 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["AEFFE8FA4E70F831"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 60 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F0E1FBD596EB31EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 65 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["7D8C81B133D7108D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 71 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["70C09F0CA63CAD09"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 71 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 8 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A0A0AC5891864C1D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 8 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 47 2 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["9584D0C6F674AA9E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 47 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 47 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["4AF7F7C4B0F980F3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 47 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 47 45 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["1E824F565D7EF73A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 47 45 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 48 25 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["B0FEEA6463511727"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 48 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["C72898BBCA132100"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 48 58 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["76BC4B08AAF34E62"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 48 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["975BB48D4C8AEF1F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 50 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["3B5D52DC0E4603A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 50 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 50 4 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["87AB3F76FED6A71E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 50 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 51 1 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["835227FA0FA283B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 13 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["9251723DE0BD3FEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 13 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 16 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D55713431F8ADE81"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 25 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["7EC02BBF9FBA0919"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 29 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D37EF2E40F2FEB60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BE7EF556FEE7FFC9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0774F11D2B367241"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["E4C738E58EA01CF1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 51 49 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["C03137684C7A8FF2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 58 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["4444FCB60F70E8B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F6111FB72D96867D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["57E21906F47A5EBA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 70 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BA95C7E231B1EC60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 53 59 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["C106D17DEE5E6DAA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 53 59 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 54 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["1CDCBB1E195C9F1C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 15 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 54 25 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["FD4A40EB14999331"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 54 29 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["A76953E32438E9D3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 54 57 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["F02768A287909172"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 54 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["FA95096DABEC20F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["C071577A7DDC41C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 57 32 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["333CE4E8816E2F89"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 57 53 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["5B90BE033496883F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 53 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 57 59 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A8CB81E698B75148"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 57 64 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A625863064F151BA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 57 69 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["DDAA8897B564BB08"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 59 59 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["9E38A10F1EE70D34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 59 59 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 59 8 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["390D739629D8DFA5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 59 8 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 6 28 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["8DFFFC24C3822D44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 6 33 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["540500528734A602"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 6 56 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["9F3AAD6C34E7903D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 56 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 6 64 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["F6AE222578927FED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 6 69 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["D58657CFA2A303AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 60 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["51AF282975F7DC15"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["894B3FB76EF5090E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 60 32 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["AD052F8AE7195AB8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["72B62CAD9E8EA8F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 37 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 60 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E06264AF5DF8CAFE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 60 43 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["E2D421159C2A280F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 60 52 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["11D929ACB35DCF4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 60 59 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["603FA062426C2E4C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 64 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["FAFC622CA26ABE3F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D42425B04C5B09AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 8 11 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["D1D606C24103480A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 8 11 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 9 10 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["97BED77BBE63435A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 10 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["98DD7F56939FF7DC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["10D5DE48DAE3782F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 20 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["658E16CCAF07CEE0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0E5AA9B89CD1C0B0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 42 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["23ABC08A72A2531D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["8470EEEA3C48F20D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 9 52 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["A7631D972A60A087"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 55 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["7FD3AE65C40B9322"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 60 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["3EF653C4CEC9354B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 7 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["DE938E8F2E866FAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 7 L0 BSplineCurve Cylinder",
        // bottle-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["49C6CCCDE2A87E14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs with a reused context: EF 13 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["CE339BD27E951EEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 13 24 L0 Circle Torus",
        // bottle-self edge/face runs with a reused context: EF 18 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["50188614209CF035"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 18 2 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs with a reused context: EF 62 11 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["DA6E5998666F2265"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 62 11 L0 Circle Torus",
        // bottle-self edge/face runs with a reused context: EF 85 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["117C9121A440C321"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 85 24 L0 Circle Torus",
        // bottle-shift edge/face runs with a reused context: EF 10 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["07C2BA7C310F30F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 10 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 10 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A512130ABBCC2B16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 10 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 18 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["8F8D700506A891C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 18 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 18 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["52782DB1DDC8E52F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 18 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 6 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["A4B2C97636AB349C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 6 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 6 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["BFF8C115F4F7D2A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 6 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 8 54 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["60B8BF1D348F8C1B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 8 54 L0 BSplineCurve Cylinder",
        // bottle-shift edge/face runs with a reused context: EF 9 11 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["42C9F13003C1D082"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 9 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["88735EFF518B47B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus",
        // crankarm-probes edge/face runs with a reused context: EF 1 13 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D8E8FC766943B300"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 1 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 11 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7CAD449E4068DEF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 11 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["935A716FBB5DA16F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["ADC8BED97662CFD6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 12 23 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2DEEB08526A5E3CC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 12 34 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A4AA731806229D85"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 39 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8A358D75FE2DB91D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 51 L0 BSplineCurve Cone: as with a fresh context (lane GCS's nearer pairs)
        ["7EEE30FD05D7E86F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 51 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 12 8 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["3EF5D9FA921C68C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 13 14 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EE69E2B8C0571193"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 13 14 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 13 20 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4C66C1C37791B9D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 13 20 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 14 17 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["91F7A87C67E62D80"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 14 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 15 11 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B7A2C8F526333AEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 15 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EF4075099D0A9C9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 16 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 15 21 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B3D229276C7DC28B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 15 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["DC60A0C5FF140CE8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["79A933FBB00C8E55"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 17 33 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["30B6A9082ED234D6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 17 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 18 10 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["7A87C2743658B5B6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["3B4C5FBA4F579963"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 21 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["3500780BB9A647EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["B92AB8170643DD8B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 18 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B00CCEA876735AA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 19 13 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["44C46E56D92308A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 19 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 2 40 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A112726D2FE8571E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 2 40 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 20 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["6075A98C36A1C8F1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 20 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 20 22 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["980BCB5E4898F786"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 20 22 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C9C0B81AC5990673"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 21 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DA058A5F681FBAB1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 21 38 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["07ADDD80DF649ED9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 21 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["684BC83570B5589B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 23 20 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CE6A08091B86AE34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 23 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["6EBC193414797611"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 24 19 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["1025EB6FFE4D4984"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 24 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["871FC74C77682877"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 24 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["18595B0B36F20D97"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 24 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DD5B2BB7CF96048E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 25 16 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D14CBF00A4F66009"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 25 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 25 40 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A53ACF9A6A97AD00"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 25 40 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 25 45 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["114ED9E8AF239143"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 25 45 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 26 46 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B1432DE277AC501B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 26 46 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["688402AB48F6FB17"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C7D0FBBFDF640375"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["EC58863A29D3D216"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["F0B1289884257200"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 35 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["31148CB261FC7F95"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 27 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["73847DDF4C7131DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 46 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BE5958BA4AAC7DA4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["5BCE8EBEFB762157"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["911C305D0E84B7E6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 29 33 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4B6CE3496D0E3B35"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 29 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 29 43 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["8F6BA81309F8ACD8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 29 43 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 3 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["197A704B1C530D86"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 3 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7FA5F76CADA696AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 3 25 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["E85AA62F442A759C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 3 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["58590B0B9B554E6D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 3 35 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["1BA8A5F7D7F5A4E5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 3 40 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["17D225AB19DDC8B6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 40 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 3 46 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0B42AAB04DEEB610"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 3 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["AC734BEA1CC7A4C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 30 14 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4BEAED720DAF4B9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 30 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3B6DEF4F8F354A9E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 30 25 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["70C0B01C14301B93"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 30 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["91626461DE20A8F1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 30 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["F75E794EB9D2686B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4ECCD967F3122E19"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 32 20 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["176DB6178B0D4718"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 32 33 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E9D953EB8FD0F8A9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 32 42 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D4D833929E212345"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 33 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["6573BB340A91DF3A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 33 23 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["86CCE560F7928AF2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 33 33 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["477C15E60C4E142E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 33 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 33 38 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["149CE833CC2C8943"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 33 44 L0 BSplineCurve Cone: as with a fresh context (lane GCS's nearer pairs)
        ["226C401C762B0608"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 33 49 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["C0B2DB4039340DCF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 34 43 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F2811442230FD15A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 34 43 L0 Line Cone",
        // crankarm-probes edge/face runs with a reused context: EF 35 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["FC05B0FB19AFCE99"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 35 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["F9F962489135AA5F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 36 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E7B95720D3898D14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 36 25 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["F1492D489E5DBDA0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 36 32 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["E5D7C5BD154D953F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 36 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A4EBE1CAA3104A23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 38 47 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["DE3D5DA2B8A988FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 38 47 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 38 52 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["287AD20F02D920B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 38 52 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["EDD141D1291E761F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 39 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B7E49B0D6C0D6D65"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 39 21 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["AB81D8FA7192B0CA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 39 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["6AFCB6C133FBE712"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 39 31 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1B2989E739F5CCE2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["77D3A81837F428F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["102BB2AF8ABC40D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["86EE9ECCEC9B466A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 5 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2582EDD20B402C7E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 5 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 39 52 L0 BSplineCurve Cone: as with a fresh context (lane GCS's nearer pairs)
        ["C32B99BF4D1D01FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 52 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 4 16 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["6B0515B05DA4C103"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 4 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 41 42 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CDEC7CC1CC88A0ED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 41 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 42 10 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["A252B7986C87D003"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 42 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["589061C4D0F82508"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 42 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0B54AFD482F93760"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 42 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 42 35 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["077952B13C08BD9F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 42 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 44 36 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["11D1D3BDA6304853"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 44 36 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 44 52 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["B72788CCE8648B8D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 44 52 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 45 10 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["9DAF8AA7B0FABFEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2FB80EE9531C9795"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 21 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["7596322F6C2296EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 32 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["B4E769E35352D396"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["012A340DABD4DCA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D8D845484BDF7DD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 45 49 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["87692299B7BDE85F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 47 17 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7F196EF4E4054D74"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 47 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 48 11 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["283D0133554F7B07"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 48 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 48 21 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["7854E9563C87B2F9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 48 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 48 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["7101DABE5807D45C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 48 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 49 17 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["00A10D2699AEE3D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 49 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 49 39 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["16A8C8D8C2DFEF36"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 49 39 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 49 47 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["D38D031718F7436D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 49 47 L0 Line Cone",
        // crankarm-probes edge/face runs with a reused context: EF 5 41 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3960D980AA9DB82C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 5 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 50 31 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["485B34B8CD7342E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 50 31 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 50 41 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EAF93DF43F654160"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 50 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 19 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["9D9E823D0143802F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 51 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D0CEDDC961B22A0D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 51 31 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["6BDB880733054F76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EF3B72B2DCC0BB46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AB906ED3B18B2681"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["45C8E80795539EC4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 54 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D7427E1983511A44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 54 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["EE0AB95707704A27"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 54 23 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D67398F4B7B74406"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 54 34 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["14BB2696D984A7EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 54 39 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["5B6A35626CCC1F87"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 54 44 L0 BSplineCurve Cone: as with a fresh context (lane GCS's nearer pairs)
        ["DA7CC547AF38D3E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 54 50 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["1D898B9F524CCDBB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 54 8 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["43CBF38EE7ECC4EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 56 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1D1010DDC34DA09D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 56 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["27E5A22E10AD3316"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["5C87007F8D14F68A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["1D1A4632FDD90216"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 57 34 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["308616520455E49B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 39 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8B6D217E4B2D7055"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 44 L0 BSplineCurve Cone: as with a fresh context (lane GCS's nearer pairs)
        ["E46D8A4E46676D59"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["A666712453521711"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 6 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["249C968F60131DD2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 6 31 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E4BC1966DF5F04B2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 6 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AC64EB8B76CDCC23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 6 4 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["1309BED25BDDD8E7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 4 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 6 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8EA2517A0F70A854"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 10 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["62F6AD105A7FB233"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["3402ADFB54A0C9EE"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["654528FF87741D70"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 60 31 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7C1FDDF6710F747E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7B147FA839584293"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BBAAA7558B5252E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 46 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CAF99EE3A681EC4D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 17 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E8BDF44AC60EECDC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 36 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1E39E72304CFE6C4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 36 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 46 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["006FE7EA0CE7FAC9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 46 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 51 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F02CD77D3BC8541F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 51 L0 Line Cone",
        // crankarm-probes edge/face runs with a reused context: EF 8 14 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["372475B3F2B38CB6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 8 14 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 8 45 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["5A7E75D6AA59E722"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 8 45 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 8 51 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["8097D3B248D87110"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 8 51 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3A349CD4B1D0644C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 9 19 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["368D22F8F265BBCB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 9 24 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["043B3AB30E708B7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 24 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["F96936CEDA9935D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 9 35 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0FF68361DC15A2F0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["FDF09BB9D75E2487"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 9 50 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2E1C4E0CDA836F9B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 9 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["228B4B70CEE0288F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 9 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 101 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E036A2DEE95047F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 101 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 101 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A05DAEC8F608E65D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 101 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 102 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["479AFAB6767D8C76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 102 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 103 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B41649C462A80D60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 103 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 108 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3CECB2AF5A51B55F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 108 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["3A6BB723880E74FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 108 33 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["176A03C8D9FBB8B0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 108 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DBC36E6DBA4E4A5C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 36 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 110 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CF9FEB7914FB76A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 110 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 110 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E1DDA3FFDB112D28"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 110 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 110 33 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A22232ADE2A5AA8A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 110 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 112 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B58A83FAE02435C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 112 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 112 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2976AEC1B20E694C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 112 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 115 45 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["705C376085B00158"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 115 45 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 116 44 L0 BSplineCurve Cone: as with a fresh context (lane GCS's nearer pairs)
        ["6875834BDEFBB3EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 116 44 L0 BSplineCurve Cone",
        // crankarm-shift edge/face runs with a reused context: EF 117 36 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4F8C73D801D9AE57"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 117 36 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 118 33 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BCDFF9EACBE30F72"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 118 33 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 119 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C9D73BEE6F901B5B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 119 13 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 119 34 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["92710B803D9F6294"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 119 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 119 42 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E857216993B3EFBC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 119 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 121 3 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["7BB4C5CFD008D831"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 121 3 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 129 31 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EA6D833AB0F7DC90"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 129 31 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 129 34 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8B7D17DF647A18FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 129 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 131 44 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F6A335A882593E6C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 131 44 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 134 31 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8D6CF03A7E302C8C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 134 31 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 135 34 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["96C1F847C03C293A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 135 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 135 42 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E26E0DFA4DDAF07A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 135 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 15 27 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["3F869729A1AEC934"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 15 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 16 27 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D4B8F8C15DEA1D16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 16 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["46694D8848680035"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 18 5 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["EDDE8890FF7079E6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 18 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 19 38 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2FB9DC5CDA440947"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 19 38 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 3 42 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["48DBE6A070BD5C18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 42 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 3 43 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["13A731A1422AC8E5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 43 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 3 45 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["F2473B00ECB5593D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 45 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 3 51 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F711E0C3CFE4381A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 51 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 3 52 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["C5CCF7162D74672D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 52 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 40 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2D49B8A88017A91B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 40 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 40 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["52681B3795190289"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 40 26 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 44 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7A3F4F63C12FF7EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 44 13 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["AC9A7D51FD835147"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 46 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0D95C42BC13CDCF0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 46 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 47 5 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["BEB87E9D74E48BCD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 47 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 48 20 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EF2ED529C940212E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 48 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 49 27 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2B89F87E5B9403E1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 49 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 5 43 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F9758C70C886409B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 5 43 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 5 51 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["2FA7406EFD084B60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 5 51 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 5 52 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["0100976CF4571B18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 5 52 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 50 24 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["63C5977CEB6556C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 50 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 50 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["A79E50C903BC4EF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 50 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 52 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["78A7AF4DE1A76296"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 52 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 55 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CFDB212D42C6E991"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 55 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 55 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["083BE90AF404711D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 55 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 56 24 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["E26E3A159D19AC2F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 56 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 56 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["1ABEE76DAB9DB58C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 56 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 57 20 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DABEC99A8FA6F541"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 57 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 60 5 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["9AA2033FA0DC7050"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 60 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 62 7 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["57E2F6D79EA995EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 62 7 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 79 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["5039C3D0F4136AD6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 79 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 80 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["41354101FDEE30B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 80 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 80 30 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["7C1E02A8FD08415B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 80 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 81 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["D591DFBB849A9A23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 81 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 81 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8CD245648F65F6CF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 81 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 86 15 L0 Ellipse Plane: as with a fresh context (lane GCS's nearer pairs)
        ["6998D816FB1AE2A9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 86 15 L0 Ellipse Plane",
        // crankarm-shift edge/face runs with a reused context: EF 88 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["3894E67F8AF25FF7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 88 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 89 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["4DACD5CC455F3CC0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 89 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 89 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4566276492B11775"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 89 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 91 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4DDA8DF8FBAE5F0B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 91 17 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 102 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["996427213BACEFA8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 102 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 103 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C967239F85A1F5AA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 103 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2A6E19AB1875BA59"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 2 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["9E680A152BA16D03"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 4 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["91E29EF6A163175D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1312EFE3B5D87108"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 19 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["90D796C01625E866"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 19 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 19 44 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["27A0984EB21F5E6C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 19 44 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 21 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["87C30D57DA713268"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 21 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 23 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["68A5BD33C2EAFCE5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 23 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 24 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["9371DD8E90CBB4F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 24 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 41 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["895596E918D25FA2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 41 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 44 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DBDBB0F15EE25B38"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 44 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 45 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1F759413394B1F11"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 45 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 46 6 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["ECE94A2CCF26D0F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 46 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 83 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["82329AD7DE3692BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 83 13 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 84 39 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["F854CC62DDE974F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 84 39 L0 BSplineCurve BSplineSurface",
        // pumpnut-shift edge/face runs with a reused context: EF 16 10 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["36887CDD8F08E324"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 16 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 16 13 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["B5DA27C5A3E437AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 16 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 16 6 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["5162537DE590FDA3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 16 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 27 5 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["ACD61BFE83F748B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 27 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 30 16 L0 Hyperbola Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["85510865451CB5C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 30 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 30 5 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["9FCA35D552BEE273"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 30 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 30 9 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["6459A3DBB5116864"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 30 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 31 17 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F809CC09D66476A7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 31 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 31 5 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["DF999D27F53510D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 31 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 31 9 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["34C08AE180AA99A1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 31 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 17 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["EDD91EEC39A8B94F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 20 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["BA6DC2A5A98DF76D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 20 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 5 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["69AA8201065E5B98"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 6 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["A891762709255484"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 6 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 39 2 L0 Hyperbola Torus: as with a fresh context (lane GCS's nearer pairs)
        ["6F148BB39472CFEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 39 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 39 9 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["60C6E8392124D75E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 39 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 40 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["2A17C8974924BAC4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 40 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 41 14 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["05504EE65840FCD6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 41 14 L0 Line Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 41 2 L0 Line Torus: as with a fresh context (lane GCS's nearer pairs)
        ["EF50CDECC2B75FA0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 41 2 L0 Line Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 42 13 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["A9A7F5D989CFCFE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 42 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 42 16 L0 Hyperbola Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["3512D09546DFF7BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 42 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 42 2 L0 Hyperbola Torus: as with a fresh context (lane GCS's nearer pairs)
        ["9845B2305D2D9C5F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 42 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 43 13 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["93853DF31455AAC4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 43 14 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["47A7A0808B2F2E14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 43 23 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["8A28C2593D08A9D4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 23 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 43 24 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["CB276173476C6522"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 45 21 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["6FD74006B4DE8AC3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 45 21 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 45 9 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["FD0589171FE282CD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 45 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 46 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["854A0BA334092427"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 46 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 46 22 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["D2BC421CA517C068"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 46 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 48 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F47D40ECEB83FD15"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 48 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 49 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["45BE45998DBC965B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 49 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 49 22 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["27707D057C06CB1D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 49 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 13 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["181C399355265E12"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 14 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["3463A45003A79705"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 16 L0 Hyperbola Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2C9935EB95904A91"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 51 2 L0 Hyperbola Torus: as with a fresh context (lane GCS's nearer pairs)
        ["61A5949C33D3EED8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 52 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["B3352A8EC00764D4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 52 14 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["05B4BD60959B1410"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 52 16 L0 Hyperbola Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["B4755A4DB7C86800"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 52 2 L0 Hyperbola Torus: as with a fresh context (lane GCS's nearer pairs)
        ["452F38156173B41F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 53 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["4A27DC0986E5C827"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 53 14 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["3F1517A26360862B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 53 16 L0 Hyperbola Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["FFC37F70F3F9AB77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 53 22 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["87ADAB01AF1EA73D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 53 24 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["E2090053B098A512"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 55 13 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["99CDFEB4F15AE62B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 55 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 55 14 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["9BC312AE15355EA8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 55 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 55 24 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["A75F0C668EA16C99"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 55 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 57 10 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["E5F1389B7720058C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 57 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 57 20 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["60DE8998A6E2F493"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 57 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 57 22 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F1117CC799CCE81E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 57 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 57 6 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["30FFACD93550A081"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 57 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 58 17 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["C0AF453086A00109"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 58 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 10 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["B226B49CE13EE669"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 13 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["DDC13C9E3B2ED915"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 17 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["810246E217452207"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 20 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["62098F766C42F1B2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 22 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["B05D03B110D50E8F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 23 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["99DCF720942E9BE6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 6 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["396114E3B41CE333"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 62 20 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["498B5F737841AF8B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 62 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 63 17 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["02B1011E5B3CAB87"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 63 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 64 10 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["7FBA59032FB1C73C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 64 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 64 22 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["E60896241BCAC78C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 64 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 65 23 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["4A652F2B75863B4C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 65 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 65 24 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["FB1643A210552CF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 65 24 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 66 22 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["CE1BF22D0913D6E3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 66 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 66 24 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["C4FA36420FD7F0A5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 66 24 L0 Circle Cone",
        // shell1-self edge/face runs with a reused context: EF 106 39 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BE459E08A5F142F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 106 39 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 111 40 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AB4F30373394DA02"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 111 40 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 135 55 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8B084B5A1365A085"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 135 55 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 201 59 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E3205F55E49951C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 201 59 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 208 97 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["21770952CBBFA1A8"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 208 97 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 214 95 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B4A09FF7A902719F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 214 95 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 47 21 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["582E3005C62121E7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 47 21 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 90 38 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E779CDAE9E19F298"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 90 38 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 94 30 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C6D7D0298B536F01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 94 30 L1 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 1 7 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E8AAF2C132F930A1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 1 7 L0 Circle BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 12 1 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["2EFB10D6C949A56B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 12 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 12 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2CD36871B2EC129D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 12 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 15 1 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BD9C55AF1DE902E8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 15 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["F3B3336F7353645A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["81ACE48ADE9E4026"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 2 7 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["C60A24B9012D896B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 2 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 5 7 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["276614301BD55FEA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 5 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["EBABDE6A55AB71AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 6 7 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AE4A2289D0F42E3C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 6 7 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["8035021AA57866F0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["57E3EAFFDEABF4E8"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 12 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EE4B04D9F06271EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 12 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["057653937890714F"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 14 1 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["77EFDD65F89035A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 14 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 14 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["F52F4277EBC17E8D"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 14 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 2 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0D7E7A1524D82203"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 2 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 4 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D3DC68CFAF67EC9E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 4 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 8 1 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3A3A6818558DFA9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 8 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 8 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["19C47B882D0943C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 8 3 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 1 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0DEB7750C3FAEADE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 1 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4126306AD20779C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["10B0A771E22E7A13"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 7 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["35075D4257E742A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 7 2 L0 BSplineCurve BSplineSurface",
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
