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
        // ball-probes edge/face runs (fresh context): EF 15 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F2F2C0F59E1F87C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 15 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 16 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["61B13CCD29BDC95C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 16 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 26 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["447F004D820D85DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 26 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 26 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AA1BBC1F29561B63"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 26 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 27 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["273D62A7013B5892"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 27 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 27 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["3E7DC966A0F1A803"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 27 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 30 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8D49671C0436CCD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 30 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 36 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["01981A650A2A784B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 36 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 39 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6B155D6125A18A54"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 39 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 39 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["30A54761B4988787"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 39 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 47 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1E267C4B70CC87EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 47 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 54 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8CF7B4BE6585BF4C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 54 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 60 6 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["514ED43D501619BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 6 L0 BSplineCurve Plane",
        // ball-shift edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["70324201FC0ECC4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 27 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B0CE12B563C71086"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 27 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 30 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C50139DF6EEE1A3C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 30 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["609A8F3AB080E7C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 30 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["96AA36D59CCF9271"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 33 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E4FAC36044C45EF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 33 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 34 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["A3806E56E61BFDA1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 34 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["A0254EA5CAE34461"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 37 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["17E3A3A88D085687"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 37 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 38 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["F9BA02F016D1EBE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 38 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 41 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["448AEB01967B4263"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 41 14 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["114DDA8AB0C8FBCA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 15 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["94608B309111F7B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 15 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["4243FC761A652765"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8E67253F45E87872"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 17 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EEF6F9DA1F5C77A0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 21 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EF70F16EC5126936"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 21 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["813E3F12B7B1C244"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 21 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4EEABB6608D3482F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 12 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DB85FA677D90DEAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 34 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F8868D0D0E773F60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 34 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 38 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B9582ABB706EE9B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 38 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 24 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1563A99AFEBDD248"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 24 50 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["1628A40D0681603D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 24 55 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["56DA8AD5EA7B0DFD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 24 63 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8D6A37CCC26EFD1A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 63 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 66 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1EAF5FFB103398AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 66 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9B3F412FCFFFA45A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 70 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7CED229FD746404C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 30 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4C8F3E6C78F7E69E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 31 4 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7A72641F01E71864"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 31 4 L0 Line BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 33 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B4B970DE2A887706"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 33 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 33 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["03B9F217106AD132"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 33 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 33 65 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["12C6436DC865F078"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 33 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["425425AF0471B826"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 19 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7839D618A92D4991"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 19 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E6A618DA95D3A0FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 50 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C90B9E0E702D355D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 39 55 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["380449B538233939"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B77C202E5134669F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 40 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["D2BFD3F3A50CAE53"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 40 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 50 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["BD010F0E0966C27B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 45 71 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["69D0011283EBEEA9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 71 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 48 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E555DE543A33BEE8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 48 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E741905007D1DF30"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 13 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["63053A62DB8685CB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 13 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["71EC12905EA5CFDC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A03868F7C7890923"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 70 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["CA2CA089194DE119"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 54 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["EB2E00AC3E40A24B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["59374DCA64AFD777"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 57 53 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FDD4D9ED72C925B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 53 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 6 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["89F30F7B064F8C68"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 6 69 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B4C10970F8B78953"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 8 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3C09894660CBADE9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 8 11 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 9 10 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["03F04E1DF890EFA7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 10 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7265DFBA3C583BAC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["429137E43DC0C173"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["30E39313D668865D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 55 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7013391470D7F325"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 55 L0 BSplineCurve Sphere",
        // bottle-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["69E22A24D1E89469"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs (fresh context): EF 62 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3184B857753CA09C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 62 11 L0 Circle Torus",
        // crankarm-probes edge/face runs (fresh context): EF 13 14 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A46C0A5E19996CDD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 13 14 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 14 17 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B150A7A0CD09372B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 14 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 15 11 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2D145B82442A1C3A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F098DD9718CE74F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 19 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["22F108D8C177DDE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 19 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 24 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["854BD3ACDF917AE8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["338C27897E56D36C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["832510A5B0A0BD4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 27 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B8317231C48FF513"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7105296BE231F148"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 30 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C1D0612A8321C44F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 33 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["199948E78409F139"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 33 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 35 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF51A026EDB2AB5E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 35 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 36 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["08766547C5E08E43"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["786C655C8FD6E90E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["697326DF104929EE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 49 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["30E336B755BF15C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 48 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4B9A0AB80E03CD46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 48 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 50 41 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["256D2DB22A8D2102"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 50 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["51ADD41AC73D245C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 60 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1C7645923A88F170"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 8 14 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["208B168ECFABB13E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 8 14 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["943F67A07BF2EAD0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 9 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D330AE41D79E8294"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 9 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6FFDBAE653AD57FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 24 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 9 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["67CA6AC7F25511D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 9 50 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1B838B753E8F1F34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 9 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CA96A15DDA6A9871"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 9 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 102 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F8DAB00EA2F3C90C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 102 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 103 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["02FE3C82F321FFDC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 103 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 108 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9D8FF9BFDB25AF16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 110 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["21DAA97EE2B6EFEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 110 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 112 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["11A388AE10AD2CE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 112 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 19 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8F3E7D1590CB873F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 19 38 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 3 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["33C3F48AB6CD6094"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 51 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 3 52 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["578DD491362D872C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 52 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 40 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A7C64F62E338C743"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 40 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 40 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CAF80ED3447ED4E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 40 26 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 47 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AAE1CD7F6FA21A55"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 47 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 5 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0A7C75DDD3018876"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 5 51 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 5 52 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B87EF41C04E40F14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 5 52 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 56 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FC40AF8FB8E38381"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 56 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 57 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EF96AAA010EB6A40"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 57 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 62 7 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A5A84A715F062B63"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 62 7 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 80 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D4B327AAC951B17F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 80 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 81 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["9BD46D2205A65EC9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 81 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 89 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D4A144477C45AD37"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 89 15 L0 BSplineCurve Plane",
        // pumpnut-shift edge/face runs (fresh context): EF 16 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["00B8DB36F7DBB040"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 16 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 16 6 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8D73F12A138E9479"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 16 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 27 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["1A593047B7C04F01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 27 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 30 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D33C230A313F2A4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 30 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 41 14 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8C92E0FB2E54B61A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 41 14 L0 Line Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 43 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E48B90979D2CB8F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 43 23 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9462A8A6741ADA64"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 23 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 43 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["409170BA69F1795C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["23463C490B9721D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 52 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["FE2EE24F79D1E409"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 53 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4A4E8C3C4F7B1F3B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 10 L0 Hyperbola Cone",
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
        // pumpnut-shift edge/face runs (fresh context): EF 61 20 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E784223D93487FEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BC10D896914F5BAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 6 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["6FD5F49FD7555A36"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 62 20 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["5C1194E5B19CFBA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 62 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 66 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["76AF67546D812F6D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 66 22 L0 Circle Cone",
        // shell1-self edge/face runs (fresh context): EF 201 59 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["444519F1DB937D8E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 201 59 L1 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 1 7 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C96DC3C3BCE64BB8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 1 7 L0 Circle BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 15 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["59524959BEC35769"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 15 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 6 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F6B9C0D2B1BC6FB7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 6 7 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AE0063D031F871DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A11309CD959AF440"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 14 1 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EDFF22E89CABDCAE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 14 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A60DC3560BBBE347"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 14 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 8 1 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0B11BCD0F5DE6F0D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 8 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A0FF3E3C4B0CDFD1"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 8 3 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 15 4 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["0EFEEAFC969CBE3D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 15 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 16 13 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["1E11B78DAE2DF61F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 16 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 26 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["988A6335EBF1B143"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 26 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 26 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CFDE61A6443AF461"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 26 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 27 2 L0 BSplineCurve Torus: as with a fresh context (lane GCS's nearer pairs)
        ["D46E0239BE2A8C3C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 27 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 27 5 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["E5F8D4786B1B6C8A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 27 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 30 12 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["B9733905B8795869"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 30 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 36 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0E511A834EF344DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 36 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 39 13 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["0138A4DE8B432AB5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 39 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 39 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["CEC39841438E79BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 39 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 47 13 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["D405ED114926E795"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 47 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 54 3 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["D3FA1410091E9AD3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 54 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 60 6 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["A1EE682D5961AF2E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 6 L0 BSplineCurve Plane",
        // ball-shift edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["02715B3329FEE86D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 27 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["76DF35A551B8C670"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 27 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 30 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["988CBAF5126EE6DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 30 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["AFF8BDD49779C8AB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 30 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["C868CD84029FBCBF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 33 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["6CB7C82C26FE0982"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 33 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 34 10 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["F837D5BAD2B859BC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 34 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["5FD7D7FC6CD25F4E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 37 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["891E36B56D63A2B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 37 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 38 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["A198903C7043AF71"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 38 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 41 14 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["AE65179F1E63F3C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 41 14 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["8A488E081A209739"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 15 43 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["EE534E9D54697209"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 15 52 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["FA59E91B558884A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["720CE09F647FBB75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 17 24 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["995E285ADBDACFF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 21 18 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["510E42B75C6B18FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 21 29 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["4E1EE60505365116"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 21 58 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["02A72C2808871850"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 12 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["9EEED05B06CA6BA8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 34 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["950F4FEB57B46894"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 34 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 38 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["A97ED811ED6820B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 38 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 24 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["83F9D2F33E96C311"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 24 50 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["108D7C6C02FE74A9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 24 55 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["764D355D8C1C3217"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 24 63 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["DB9BB6D594469C13"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 63 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 66 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["5DE9B8CDAA094FC7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 66 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["E9FA1D47BBCB424C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 70 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["930643CFF6500DBB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 30 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["5A8FD2CE444EF982"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 31 4 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["2422A3047B71E3BE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 31 4 L0 Line BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 33 20 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["31BD6C35985ED629"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 33 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 33 28 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["8432DCD09C96095C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 33 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 33 65 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["30B7591F6ABE7DE4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 33 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["DD8646883A97BD4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 19 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["AF264C4624A41D7B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 19 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["BCB6CF88A1373525"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 50 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["537A98C814482682"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 39 55 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["80E007E82C2054B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 55 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 17 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BF4653CADFC0E676"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 40 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["D61A5915351880EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 40 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 50 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["AEFFE8FA4E70F831"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 50 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 45 71 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["70C09F0CA63CAD09"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 71 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 48 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["C72898BBCA132100"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 48 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["975BB48D4C8AEF1F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 13 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["9251723DE0BD3FEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 13 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 29 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["D37EF2E40F2FEB60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 58 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["4444FCB60F70E8B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 70 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BA95C7E231B1EC60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 70 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 54 62 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["FA95096DABEC20F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["C071577A7DDC41C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 57 53 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["5B90BE033496883F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 53 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 6 33 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["540500528734A602"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 6 69 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["D58657CFA2A303AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 8 11 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["D1D606C24103480A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 8 11 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 9 10 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["97BED77BBE63435A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 10 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["98DD7F56939FF7DC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0E5AA9B89CD1C0B0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 52 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["A7631D972A60A087"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 55 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["7FD3AE65C40B9322"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 55 L0 BSplineCurve Sphere",
        // bottle-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["49C6CCCDE2A87E14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs with a reused context: EF 62 11 L0 Circle Torus: as with a fresh context (lane GCS's nearer pairs)
        ["DA6E5998666F2265"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 62 11 L0 Circle Torus",
        // crankarm-probes edge/face runs with a reused context: EF 13 14 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EE69E2B8C0571193"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 13 14 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 14 17 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["91F7A87C67E62D80"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 14 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 15 11 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B7A2C8F526333AEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B00CCEA876735AA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 19 13 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["44C46E56D92308A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 19 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 24 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DD5B2BB7CF96048E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["EC58863A29D3D216"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 35 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["31148CB261FC7F95"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 27 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["73847DDF4C7131DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 46 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["BE5958BA4AAC7DA4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 30 14 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["4BEAED720DAF4B9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 33 33 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["477C15E60C4E142E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 33 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 35 16 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["FC05B0FB19AFCE99"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 35 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 36 42 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["A4EBE1CAA3104A23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 41 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["102BB2AF8ABC40D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["012A340DABD4DCA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 49 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["87692299B7BDE85F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 48 21 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["7854E9563C87B2F9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 48 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 50 41 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["EAF93DF43F654160"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 50 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["1D1A4632FDD90216"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 60 36 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["7B147FA839584293"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 8 14 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["372475B3F2B38CB6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 8 14 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3A349CD4B1D0644C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 9 19 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["368D22F8F265BBCB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 9 24 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["043B3AB30E708B7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 24 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 9 35 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["0FF68361DC15A2F0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 9 50 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["2E1C4E0CDA836F9B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 9 9 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["228B4B70CEE0288F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 9 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 102 17 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["479AFAB6767D8C76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 102 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 103 37 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B41649C462A80D60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 103 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 108 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3CECB2AF5A51B55F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 110 20 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E1DDA3FFDB112D28"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 110 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 112 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["B58A83FAE02435C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 112 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 19 38 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2FB9DC5CDA440947"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 19 38 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 3 51 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["F711E0C3CFE4381A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 51 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 3 52 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["C5CCF7162D74672D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 52 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 40 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["2D49B8A88017A91B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 40 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 40 26 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["52681B3795190289"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 40 26 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 47 5 L0 BSplineCurve Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["BEB87E9D74E48BCD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 47 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 5 51 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["2FA7406EFD084B60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 5 51 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 5 52 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["0100976CF4571B18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 5 52 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 56 24 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["E26E3A159D19AC2F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 56 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 57 20 L0 Line BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["DABEC99A8FA6F541"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 57 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 62 7 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["57E2F6D79EA995EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 62 7 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 80 16 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["41354101FDEE30B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 80 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 81 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["D591DFBB849A9A23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 81 15 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 89 15 L0 BSplineCurve Plane: as with a fresh context (lane GCS's nearer pairs)
        ["4DACD5CC455F3CC0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 89 15 L0 BSplineCurve Plane",
        // pumpnut-shift edge/face runs with a reused context: EF 16 10 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["36887CDD8F08E324"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 16 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 16 6 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["5162537DE590FDA3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 16 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 27 5 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["ACD61BFE83F748B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 27 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 30 5 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["9FCA35D552BEE273"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 30 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 41 14 L0 Line Cone: as with a fresh context (lane GCS's nearer pairs)
        ["05504EE65840FCD6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 41 14 L0 Line Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 43 14 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["47A7A0808B2F2E14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 43 23 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["8A28C2593D08A9D4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 23 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 43 24 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["CB276173476C6522"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 2 L0 Hyperbola Torus: as with a fresh context (lane GCS's nearer pairs)
        ["61A5949C33D3EED8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 52 16 L0 Hyperbola Cylinder: as with a fresh context (lane GCS's nearer pairs)
        ["B4755A4DB7C86800"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 53 10 L0 Hyperbola Cone: as with a fresh context (lane GCS's nearer pairs)
        ["4A27DC0986E5C827"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 10 L0 Hyperbola Cone",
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
        // pumpnut-shift edge/face runs with a reused context: EF 61 20 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["62098F766C42F1B2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 22 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["B05D03B110D50E8F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 6 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["396114E3B41CE333"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 6 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 62 20 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["498B5F737841AF8B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 62 20 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 66 22 L0 Circle Cone: as with a fresh context (lane GCS's nearer pairs)
        ["CE1BF22D0913D6E3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 66 22 L0 Circle Cone",
        // shell1-self edge/face runs with a reused context: EF 201 59 L1 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E3205F55E49951C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 201 59 L1 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 1 7 L0 Circle BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["E8AAF2C132F930A1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 1 7 L0 Circle BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 15 1 L0 BSplineCurve Sphere: as with a fresh context (lane GCS's nearer pairs)
        ["BD9C55AF1DE902E8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 15 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 6 7 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["AE4A2289D0F42E3C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 6 7 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["57E3EAFFDEABF4E8"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["057653937890714F"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 14 1 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["77EFDD65F89035A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 14 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 14 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["F52F4277EBC17E8D"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 14 3 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 8 1 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["3A3A6818558DFA9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 8 1 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 8 3 L0 BSplineCurve BSplineSurface: as with a fresh context (lane GCS's nearer pairs)
        ["19C47B882D0943C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 8 3 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 1 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E2A117F62B1AC9F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 1 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 10 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1DAE4D289B0E499E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 10 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["24799322100E122B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["468A0D19729519F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 15 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1EDAEFB73D805177"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 15 9 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["88702352E4CA9DE9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 17 11 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["407931297AA3BD35"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 17 11 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 17 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1E9628D25EE6290E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 17 2 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 18 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["58593D8BF9AC97B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 18 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 18 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D6AF46CA3D8D00E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 18 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 20 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["802EBDE83667F504"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 20 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 21 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6A687D953C9C1AA9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 21 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7ECA30080EF2F818"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 21 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["47CB0912D6888E42"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 21 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 23 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EF81AEA52CAC69CB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 23 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 11 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EFB33BFA4234456A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["13F6054210953EA9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AAAC8A5BCCE89DD4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 24 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BAA282343D19BB43"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 24 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C738C0F17698B19C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 24 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["273D310BC8B17F01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 24 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["93CD5177EB56C220"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 28 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F7494974E70B2584"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 28 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 28 4 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F2C5FE5008AF9D0D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 28 4 L0 Line Torus",
        // ball-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4E7DD85029E6B266"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 29 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8C058D572FC0BC9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 29 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 3 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["64E9B845A4919A88"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 3 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 30 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AE9B1EBED09C8F77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 30 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 30 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["2DB1FC5B6BA1CAC5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 30 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5215FED8F248ED69"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 32 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D73E2BCB695396F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 32 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 33 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8873F9BF88368D3A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 33 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 33 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["18814269DF4D15DE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 33 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 33 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2D3C14EFB9F668FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 33 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 36 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["38FDE4568E266080"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 36 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 38 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4D0B923F87AF2E3E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 38 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 39 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["3CC7269B2184DCAC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 39 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 4 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["485DD3C3163650DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 4 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 41 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C08B2E17DA55E0AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 41 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 42 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["86BB26E6A1D04860"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 42 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 44 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["806CE9024E6013B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 44 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 44 15 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["925910FBB14C7486"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 44 15 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 45 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["81FE84EDA0E444A7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 45 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 45 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["E8B0FBD2AE1BE173"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 45 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 47 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2C61FD5B431252FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 47 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 48 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D83BD974309CB9D5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 48 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 50 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D05C35B1E2205061"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 50 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["90964D9E3BE1B2B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 53 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3E753D9C0E056CC0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 53 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 54 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DEEC47C3EF3CD3D6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 54 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 54 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2DE1344337C34D4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 54 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["2E2D3824C1D26B27"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs (fresh context): EF 57 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["9FA7F93C8B0B23EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 57 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C88F53884E4AC17D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs (fresh context): EF 59 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E00EA0198DD917CF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 59 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 6 15 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EB24B2F54106ED75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 6 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 6 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["AE9BB9F483470817"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 6 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 60 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DC299BCF8ED7EDBB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FFCB832384C8D85D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 60 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D75F5AA11E78C850"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 60 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs (fresh context): EF 7 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["849D50B580E9F074"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 7 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 8 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["15A4952373AAD3D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 8 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 8 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["837ABEEAD33AA003"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 8 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 8 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1F8698046FEA1643"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 8 4 L0 Circle Torus",
        // ball-probes edge/face runs (fresh context): EF 9 11 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0252D33748194D30"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 9 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs (fresh context): EF 9 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2D2DEDD54E227B2E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs (fresh context): EF 9 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 23 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["722F6D36F846DF96"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 23 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 23 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1DB796EC247D79E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 23 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 23 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["F3E26FF4464334B8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 23 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 25 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["B5688EDDAB5AB3E7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 25 2 L0 Circle Torus",
        // ball-shift edge/face runs (fresh context): EF 28 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["97AEF6E520FC5D92"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 28 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 28 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FF493CE862F03CE0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 28 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 28 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["4414C7B92A3EB38E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 28 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 29 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1DD26481588AB0B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 29 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 29 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9CBD54AF0C118F35"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 29 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 30 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EBF3FED4D14E7AFF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 30 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 31 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["62A32245F0AAA88F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 31 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 33 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7DB08B739B4EC19C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 33 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 33 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["5FD4A72D01DC91FE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 33 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 34 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D0BEB8803D6C434D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs (fresh context): EF 34 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BD49091D52A10367"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 34 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7BC6412B61F8904B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["267DAF07CEE67530"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2686, boxes past a B-spline's knots (21f26b033): ball-shift edge/face runs (fresh context): EF 36 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 37 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["29E8EC72C02C1F37"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 37 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs (fresh context): EF 38 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["32FD042EBF993ECD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 38 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C1C5DE0B58EA237B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 39 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["478DA9BDC23AFEC9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 39 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 40 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["9A8909E5A2051E0C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 40 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 40 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["A2220A049435148D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 40 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs (fresh context): EF 42 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BA16A3574EEF5725"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs (fresh context): EF 42 2 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 10 2 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8A7243EDEEDC55D7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 10 2 L0 Line BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4E26B759C2EF9021"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs (fresh context): EF 10 45 L0 Line Torus",
        // bottle-probes edge/face runs (fresh context): EF 12 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F995DFACD54D66C3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 12 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0D225D09ED20829D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 12 49 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E6734DE28A9F6ED0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 12 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8D5AC92C3F0AA75C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 12 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["555A778CD0BE4C06"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 15 24 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["656CB8B77D93B1F7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 24 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 15 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4B3E683180AB1911"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 5 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 15 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["86CD0C69E229A223"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 15 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 17 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["B9F4F5D6523BBDCF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 11 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 17 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["077B93619215B537"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 17 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4A728697DB911BB5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 17 45 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 18 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["DC9FB291CD039B2B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 18 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 2 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["D0B8756F5683FB5E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 2 59 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["0A576C82B79A7E66"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 21 42 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4255E7F86094A7D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 21 48 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["67CC67D655EEA9E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 21 67 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["4E7858236FF1B0CB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 67 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 21 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["039CF623369090DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 21 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D642B1C15512818F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 24 23 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F3D15219E98EE6EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 24 31 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["87B7B4FA6E28408C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 31 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 24 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["082C7B6605C40F75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 24 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D0F6C72414082925"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 51 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B0FF4DBC6BC3358C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 51 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 27 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["02DB9180E15D66B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 27 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E8AB7851ADAACA78"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 27 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 29 2 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E045E8030ADFB9F7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 29 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 29 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["66EA207F090FDBC3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 29 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 3 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3FD3BB18CAAF5AEE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 3 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 30 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5F520313594A2D8D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CCF56378ED5C440F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 30 27 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["63BCB639459DA2E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 27 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1F6EA8A3F791E996"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1D92BA0D5BBB94F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 30 48 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A168016F10A437D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 30 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["E3680F49C7717952"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 30 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["7DF2AA0D3C3AC1BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["D8D7D8AB16F443CD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 30 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["916ECFCAFF5165CD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 30 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["B3083F6FD61D7098"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs (fresh context): EF 31 11 L0 Line Torus",
        // bottle-probes edge/face runs (fresh context): EF 35 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["77A47950118AAD3D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 35 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 35 32 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BB958F91FC2A70C5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 35 32 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 35 64 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["29492C2BEFA774F9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 35 64 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 36 21 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5368DA617FAF9533"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 36 21 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 36 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3E0E91F5DA8D2E6F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 36 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 38 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["63F2BA0BD134A512"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 38 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 38 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AA661DE1BB9820F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 38 8 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 39 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4A8692A51FC1C65F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1500B68B37B73164"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 39 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8B10CB9BD0838A7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FD8A26B88ED92645"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 39 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["BB1E4AE40FE7C834"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 39 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["133A3F467AFA19D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 39 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 41 42 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A4A2BFEA8E6463E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 41 42 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 41 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["7D5F05152D7C8F2B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 41 8 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 42 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D0850C3367E712BC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 42 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 42 57 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["65654FF39FDF7C2A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 42 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 44 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4AD98BBC523DC1FE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 44 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 44 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["548A85B623B19DB4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 44 45 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 45 12 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C33A7765E4AFDD41"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B6795B79122A331F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 45 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["969AFB6C3252C06C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AFC8CF5048D23092"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["73BD846F6FEDF0FE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 45 60 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4752FB571A982C60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 65 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["48038CCB8E8CB993"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 45 8 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["8D03E75FCBA8E8D0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 45 8 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 47 2 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["60AD4BE8E08EAF0F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 47 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 47 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["8FDA3639262D0594"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 47 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 47 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["0505369259A05FA5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 47 45 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 48 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DDA100958A44029C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 48 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["90287A3EC30F0010"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 48 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 50 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["915AD4EDC726EF34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 50 24 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 50 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C234D60596D2AA8F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 50 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 51 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["3B20D9BA99EEC730"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["23593CE5B5B30A27"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["686D5F18A3CA31D4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["27C19E703FF576D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["FEE4CA573598BDB4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BB4CD3277BA702D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 51 49 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2074B227506A9CCA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["3EBABB2D9AFE205F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["231E9B50336416CE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 51 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 53 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["CB53D08CC888377E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 53 59 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 54 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C86AD8BA10A7F44F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 15 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 54 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D4AB7583C628D988"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 54 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["842E146F5DF8C226"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 54 57 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["BB50FA0F1026631E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 54 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 57 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["94B0B8F5DF9C6C20"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 57 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A31A5BE18C31DD2E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 57 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C9E10DEF72AF39D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 57 69 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7ED12D56E4F2545F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 57 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 59 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["36659409EA3C90CD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 59 59 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 59 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F98BCB916F1B9132"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 59 8 L0 Circle Torus",
        // bottle-probes edge/face runs (fresh context): EF 6 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B5330445745CE663"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 6 56 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["12DA75E7689C0A98"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 56 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 6 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["92B190B69E276560"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 6 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["730BF61635618A8A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["3C5D4ED10E887C40"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 60 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1B5486138A816FE2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["80FDBCFEF0622D2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 37 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 60 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["03F1A687A932262F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs (fresh context): EF 60 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DBDD46A503ECB5DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 60 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["A9102A1A05747F4C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 60 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3B767E80CA28961E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["2EEE9D8C6F6048ED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 60 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["42CD83ABC98365CF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 60 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["E5256C85644C5037"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs (fresh context): EF 9 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["30FB01ABBCF35AC5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs (fresh context): EF 9 42 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3192E56EE891833E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5A242699C1C1CF77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs (fresh context): EF 9 60 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["331BD5A77207CEB6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs (fresh context): EF 9 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8F2F680F1646A9BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs (fresh context): EF 9 7 L0 BSplineCurve Cylinder",
        // bottle-self edge/face runs (fresh context): EF 13 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A7DAB49CABB4E556"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 13 24 L0 Circle Torus",
        // bottle-self edge/face runs (fresh context): EF 18 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F2372E4C782DC93C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 18 2 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs (fresh context): EF 85 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A20AD1F8710B7378"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs (fresh context): EF 85 24 L0 Circle Torus",
        // bottle-shift edge/face runs (fresh context): EF 10 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BB7373BA52028E75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 10 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 10 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F6B2E1381D2A5325"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 10 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 18 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["33DF6233B0B958F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 18 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 18 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["76E41C29C330F489"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 18 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 6 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A4D670FE57ED7307"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 6 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 6 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["7A201E8D7D55AB98"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 6 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 8 54 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["82F3C2C64811D730"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 8 54 L0 BSplineCurve Cylinder",
        // bottle-shift edge/face runs (fresh context): EF 9 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["D356E32BC326C76B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 9 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BCFFCFD4288665C4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs (fresh context): EF 9 45 L0 BSplineCurve Torus",
        // crankarm-probes edge/face runs (fresh context): EF 1 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C26DB9B9491860EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 1 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 11 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4E6091F96F8900DC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 11 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5AD0B098138F8E2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CC17531DDC0AE8DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 12 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["654E6E0E676036B0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 12 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["67FC65904FD052AA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2E1FE1DD126808FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 12 51 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4B79DD3E302E605D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 51 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 12 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["69D5B41586D3ABBE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 12 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 13 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A7EA96EC2E6F97B0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 13 20 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 15 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["14F6CAC493DB53C2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 16 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 15 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1E977377C1862681"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 15 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D0FEF4B5AF00CEF8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 15 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["45DFD4DEE259DD82"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 16 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 17 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E65A3C33CC69B499"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 17 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 18 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["10D9A696CBFE63B6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["3A38029D5EC0B2A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 18 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["61C9669030F9C70C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 18 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AF03E97D6760B1A4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 18 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 2 40 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["288BED07CB107F22"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 2 40 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 20 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["222385B4BE5862C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 20 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 20 22 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["04204E65CDADF221"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 20 22 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E74F6E31FF519452"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 21 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["075F854A85974B95"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 21 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F80E8978E68B2522"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 21 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0DCFDD69D22EF823"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 21 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 23 20 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["45F2C8582E5F3F32"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 23 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7E5CF8956BBB2664"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 24 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D70D44A468B51052"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 24 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["23D65F58F5AEDAF0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 24 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1E0283D127E24177"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 24 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 25 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B808EBF325F2CF83"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 25 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 25 40 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B8573949F071D18E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 25 40 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 25 45 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A0A9027C79FA42C2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 25 45 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 26 46 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["03AA6687FFFE47E5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 26 46 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1BA9A7D011C77D8F"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 27 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["ABCBEF4E4E7A16A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A0F98DDA51DF138D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 27 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8F37962CE09F3AFF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 27 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF4FF8390ADBD702"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 29 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 29 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["95146335BF51A936"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 29 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 29 43 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["7FACA2A8EF755A06"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 29 43 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 3 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["12F85A7C8C73E8D5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 3 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B37E34C0E13EA863"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 3 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["46865E9D2A974A6A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 3 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["548ACA6BA1AC9F18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 3 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9F36FB6AFE91C3C2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 3 40 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["446CA155556A4ACC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 40 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 3 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E37988DA93AD338A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 3 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D26176CA3F1EA5B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 3 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 30 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["222D3C32AAAC3F90"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 30 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["E06BC41B6E558BD7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 30 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EA1323C913D5108B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 30 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["BABE18D55135C1B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 30 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["46A60F397FFB50B8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 32 20 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8C14E5362F85A873"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 32 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6C1E43C16B48D206"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 32 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A730307458C343D7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 32 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 33 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A9E588EBF610635D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 33 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C4E982AF8E8462AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 33 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C9940F9269F26912"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 33 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["098C73C4F6407A90"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 33 49 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1BF3B751CABD5DB9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 33 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 34 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2DAC288E925205DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 34 43 L0 Line Cone",
        // crankarm-probes edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5B2A648A387D0FB8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 36 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6370CD7DD5BB519B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 36 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C655ED326AF2A7FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 36 32 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2D4624ED5FF42B9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 36 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 38 47 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["FA55ED7D7ABD7B34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 38 47 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 38 52 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["FF3F50E7F405BAAB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 38 52 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["200323C27ED8F767"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 39 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A00A4709FB7D8CEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 39 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F7FAF6F80CC81049"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 39 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["214EAA1939FF4AEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 39 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["23E0F92C430D7A9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3BB84632E0227270"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D94522BAB425EE77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 39 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AE0A329B1ECF4F86"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 5 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 39 52 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0F9DEC9C43730321"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 39 52 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 4 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5524DA0B3A3E65EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 4 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 41 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["546FC08E2D87E7B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 41 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 42 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B458D65810BF008B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 42 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["E38A2DEA6FE1B2CA"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 42 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 42 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B1686EBDD3224473"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 42 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 42 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9C41DD0510C612FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 42 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 44 36 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["506E512B54687FA4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 44 36 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 44 52 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["75A47115021E8966"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 44 52 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 45 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8EF73C202482C0F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["02FD9A45D0E4A296"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 45 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["56B790B3EDB923F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 45 32 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["59A35FA31C2A523F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 45 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B43F5B1F1879189F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 45 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 47 17 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D21C47DCA28EC763"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 47 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 48 11 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["47C9BEED8F534A86"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 48 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 48 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DFB2C9EBE6509A1B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 48 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 49 17 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7E3DCB1819F7A7BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 49 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 49 39 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["85B3629294E0443F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 49 39 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 49 47 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E60EAEF32B771176"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 49 47 L0 Line Cone",
        // crankarm-probes edge/face runs (fresh context): EF 5 41 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["621278F3467DC029"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 5 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 50 31 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8875242E55349B22"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 50 31 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["033FBCD974DC4C57"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 51 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4DCB8735CD4D753C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 51 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CD8853A96B79BF46"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0DFD43334476E894"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7AC590544069D71C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 51 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7041F2D5081583D4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 51 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 54 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CB9A0C00BE875011"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 54 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["2F094B3384281F22"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 54 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2916F3542EB01E76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 54 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A072A8871A9A9DB4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 54 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2F6924265C3F32B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 54 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8EC5C681DFAD992E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 54 50 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["434AAE5FEC01D120"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 54 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D1641D906C2377F0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 54 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 56 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["36212B5B64C53BCD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 56 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B0C5455301E5D443"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6EF8E342B07BE087"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 2 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 57 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B6A41993C670820A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EAF0BA0358DE1838"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 57 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C42081263D316F72"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5FB484CA55FEB154"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 57 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 6 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1458B7C9FF2B8E6A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 6 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8816FE5A083E0EDF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 6 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3E94A4476A2AF2FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 6 4 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1FE68B9947973792"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 4 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 6 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2090712AF43FFA9B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 6 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["47B43BDD7A928D01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1D6514806B4CF67F"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs (fresh context): EF 60 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["739BB902F4412145"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs (fresh context): EF 60 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7CA64355ECBE84EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BBEF6E419EAF8B6E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 60 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["ED1D822D3286D0C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 60 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 17 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4DE767993E765B87"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 36 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6D5622C61FC0100F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 36 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 46 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A457251839DE73F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 46 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 7 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B516E58A346AB360"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 7 51 L0 Line Cone",
        // crankarm-probes edge/face runs (fresh context): EF 8 45 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F717CD92D2DE798E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 8 45 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs (fresh context): EF 8 51 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E8A7CE0799CAA0F9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 8 51 L0 Circle Cone",
        // crankarm-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["E30F005F47043EEC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5B71F1CB6CB5C5B6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs (fresh context): EF 9 45 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 101 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["00619F88DA1A5C9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 101 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 101 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E64B4381CA5CE8C8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 101 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 108 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["81543FA3C30F1F44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 108 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["ED3C4F5F65D09121"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 108 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DA5F42109C16D409"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 108 36 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 110 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["77BBD40CFDFAD728"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 110 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 110 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0A820E69606E8E02"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 110 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 112 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["286E067CE75848AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 112 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 115 45 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9DD9D449A119CFCF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 115 45 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 116 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F7DC3304DAA22CCC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 116 44 L0 BSplineCurve Cone",
        // crankarm-shift edge/face runs (fresh context): EF 117 36 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8961B80EF10BBA62"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 117 36 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 118 33 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["78D14FFC23D9FA2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 118 33 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 119 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["56E2D62D9F4C1831"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 119 13 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 119 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5469A757561D5960"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 119 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 119 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["13A90C24CE1F37E8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 119 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 121 3 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E858D76AF7EF2566"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 121 3 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 129 31 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["355A6E1E96ECC89E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 129 31 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 129 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EA8135B7632B89AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 129 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 131 44 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["ADE2E3087D9BB297"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 131 44 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 134 31 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9F1FE9ACAF9416E3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 134 31 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 135 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6789E0B8E2F8CB48"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 135 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 135 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9BBF16560D9389B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 135 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 15 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E0ABD82E6EF51A6A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 15 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 16 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F5EA45AD8A18320D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 16 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["005BAE7566E52951"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 18 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DE06C8445524CDB1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 18 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 3 42 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["461282F59891B142"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 42 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 3 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E4912CA16C0DA5D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 43 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 3 45 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["982DAEFD9E1E7F62"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 3 45 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 44 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D57F2B795572A066"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 44 13 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5374F927107689AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 45 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 46 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8994C708C296B4B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 46 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 48 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["06D7A31888064B52"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 48 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 49 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2DF5D5C12108FB75"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 49 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 5 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8F0A8E5018E8A57F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 5 43 L0 Line Cone",
        // crankarm-shift edge/face runs (fresh context): EF 50 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["06A67D5075DB123D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 50 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 50 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4107E8A15B608299"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 50 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 52 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A6EEFAE49896E576"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 52 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 55 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3333F21B27E189A6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 55 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 55 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["06314037025ABC12"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 55 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 56 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6423190584AAE911"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 56 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 60 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["597167A6E2403B8A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 60 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs (fresh context): EF 79 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3FDA971759948EB5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 79 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 80 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0CEE236737CF892E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 80 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 81 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F81466EF4B838F89"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 81 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 86 15 L0 Ellipse Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6D7B8E20FE92B951"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 86 15 L0 Ellipse Plane",
        // crankarm-shift edge/face runs (fresh context): EF 88 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["93123F6631A2E231"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 88 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs (fresh context): EF 89 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["820D49ECC0C64DF9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 89 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs (fresh context): EF 91 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9102D1A7DF22EA2B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs (fresh context): EF 91 17 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 102 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF8D8F7D1555240D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 102 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 103 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7AC9DA6F548E68A2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 103 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["672FF5B7D8176AC2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 2 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C425CF49B8A3323D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 4 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FF415EDDD5116C03"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 17 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["47B5948C39AF8FE2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 17 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 19 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["416FE38BD99CDDDD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 19 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 19 44 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3C18718D16C65024"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 19 44 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 21 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4D8ABDCD8DFB851E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 21 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 23 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["02F17C62943F29F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 23 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 24 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B21A38BA3C4A0ECF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 24 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 41 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0BB45663B7101001"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 41 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 44 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["49CD5E4D8E315241"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 44 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 45 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EE4CFFF3AE864823"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 45 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 46 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BEADED9D57AE91D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 46 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 83 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6BCEAB90A868114F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 83 13 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs (fresh context): EF 84 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B40444E75230CB42"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs (fresh context): EF 84 39 L0 BSplineCurve BSplineSurface",
        // pumpnut-shift edge/face runs (fresh context): EF 16 13 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["40E5EB25F0ADF7CF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 16 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 30 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["66B0D3AF2FE180C0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 30 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 30 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0A50A78ACDC6D122"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 30 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 31 17 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["08A4488D5CAC10DB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 31 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 31 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BEF744FF17D0F01C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 31 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 31 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A3B28931297C88AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 31 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 17 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["09BCF7C218946C7E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 20 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["6F6BCE1DF0723928"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 20 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E17B972BC8494CCE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 33 6 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B915252585A0FF04"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 33 6 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 39 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A0DAD523C238D69D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 39 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 39 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["CF75ED61951A2645"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 39 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 40 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["714D81EE6672A38A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 40 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 41 2 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E709255CDD64125B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 41 2 L0 Line Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 42 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B2695B2DFD9AA4D7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 42 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 42 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["50E7FD6AE7666AD6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 42 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 42 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["973EB7BC52F2CE4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 42 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 43 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["ED4F19422E16F00C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 43 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 45 21 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["CB5F0D063D6EE2BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 45 21 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 45 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["66DB1EB35D5ACFCF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 45 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 46 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["DE175723B07495D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 46 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 46 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["EF950F8CD75884C1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 46 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 48 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4A46FC462B7D5CCC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 48 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 49 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["3D8B377CC0AD8911"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 49 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 49 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C962292B94E16E3A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 49 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["03B156DCDA9CB3F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["ABC02B24727C470F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 51 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C309B6577BD0B15B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 51 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 52 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2EEDC16975626B33"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 52 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["EA533596EC3A51BE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 52 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4BC0608950344A17"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 52 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs (fresh context): EF 53 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["14EE5A6DCBE01F6E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 53 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C685109D42C68859"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs (fresh context): EF 53 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8370159338CBFB07"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 53 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C942C3562219AEF7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 53 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 55 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9744F1FE890C6D6E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 55 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 55 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E5AC55AFF257C100"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 55 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 55 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["CA2413F476CB7C82"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 55 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 13 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["66510F51376F4FEA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["111C77FC39166837"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 61 23 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["1A75395594E05525"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 61 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 63 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2DB89CC110E57C9E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 63 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 64 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["EEA5CB4E54ED8A06"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 64 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 64 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2A0D0670A59248D2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 64 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 65 23 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2993AA684D0A7369"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 65 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 65 24 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0353567F8CB74FB2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 65 24 L0 Circle Cone",
        // pumpnut-shift edge/face runs (fresh context): EF 66 24 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F81D75BCF651866C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs (fresh context): EF 66 24 L0 Circle Cone",
        // shell1-self edge/face runs (fresh context): EF 106 39 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0C6839B8E01C6865"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 106 39 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 111 40 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EDB129A778C45D7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 111 40 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 135 55 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["449601A0A4805351"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 135 55 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1C370468A9048CE3"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 208 97 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 214 95 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A62ED00E45B79BF5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 214 95 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 47 21 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E7036EFB6F781C84"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 47 21 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 65 73 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6F9A3172C7B40157"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs (fresh context): EF 65 73 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs (fresh context): EF 94 30 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7C19B46C2169840F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs (fresh context): EF 94 30 L1 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 12 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["11BD73BCB8C9FCB3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 12 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 12 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A89E716F8DC43190"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 12 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["360DF5F3858EB9D3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 15 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 16 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E7846F9B4460F07C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 16 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["9FD3862641F5E29B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 16 5 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs (fresh context): EF 2 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["58CC50DE5D1498C9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 2 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 5 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["19FE37881D8298BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 5 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["0C7CAC375C9F4D54"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs (fresh context): EF 6 1 L0 BSplineCurve Sphere",
        // wing-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["56D65F3DF60E8020"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 10 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 12 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["16DD54D0680CB787"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 12 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CD531E65C18C253C"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs (fresh context): EF 2 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs (fresh context): EF 4 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF507D90FF3DEA7B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs (fresh context): EF 4 4 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 1 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1C0CE8F5DD49796B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 1 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["01933BB34ECED686"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7CF1F74B0D2F0244"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs (fresh context): EF 7 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2AE320E34E22D885"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs (fresh context): EF 7 2 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 1 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7AA2A0C6C3B3064A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 1 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 10 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2BE7BA12BC139E45"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 10 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8C887B68D5E2BF69"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1F67773DD1F322F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 15 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["E18FB462C347719A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 15 9 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["13947B3BB5BCA680"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 17 11 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["01EA77C42827109D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 17 11 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 17 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["18B201ADD8C002B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 17 2 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 18 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["055E67206451EF9D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 18 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 18 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["93CA80B52AD55E2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 18 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 20 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["35A4860630700570"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 20 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 21 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D63B3F970D722FE7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 21 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A340B7C002396AEB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 21 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F3C2910208F22B52"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 21 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 23 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EAB23C7988515B69"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 23 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 11 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F99DD21CD39783C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B58D864FD6BABEF1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["50598917ED25108B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 24 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["08A5221C37A6E972"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 24 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8C4AEA874A6B713E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 24 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["2FBE7E9AEC9A6F0C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 24 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1C1C6B020D781BE1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 27 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 28 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["511A838688E89C72"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 28 16 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 28 4 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AFAC24C7E223BDF1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 28 4 L0 Line Torus",
        // ball-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D2104E7690A3FCA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 29 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["90D8B4F8E60CA9EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 29 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 3 12 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5649C66FAC381067"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 3 12 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 30 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F4FCAF4D7E858899"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 30 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 30 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["992498E8265977FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 30 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["34993D7FB7C27CA8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 32 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BF002F8DF6BCA9B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 32 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 33 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1B3138F2446E2BF9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 33 13 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 33 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["60FF89B700B8D0BA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 33 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 33 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["18D991E46085B035"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 33 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 36 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0C62F1B5C6A1C7D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 36 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 38 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["917617B8F131CC94"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 38 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 39 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["DD2455564D1BE454"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 39 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 4 12 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["59E96D663D3A79EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 4 12 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 41 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["991DC32F694B1386"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 41 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 42 4 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AD16B563C7DF6F33"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 42 4 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 44 12 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8D72D9C29B1A04E9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 44 12 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 44 15 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["73F37A32E9C9FE23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 44 15 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 45 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["219806DB1BDE6278"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 45 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 45 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8B2084BD78124706"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 45 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 47 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["80EF6BBC7F9F1E9A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 47 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 48 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6040CB779D921BE8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 48 16 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 50 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1D2B8A28590C110E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 50 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6D8E136A3908514E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 53 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E823F8D8FC91F114"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 53 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 54 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["716779FB12C85E5F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 54 14 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 54 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["AC22292580848457"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 54 7 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EF3CFB46F1F92D89"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Torus",
        // ball-probes edge/face runs with a reused context: EF 57 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["3D1935D91A4BAEBE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 57 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["8ACEFB050E04D766"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Sphere",
        // ball-probes edge/face runs with a reused context: EF 59 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4F9B36B51952B4E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 59 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 6 15 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8E05003E3C756EE1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 6 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 6 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["69C811B1B934A8E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 6 5 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 60 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DB2E50084D1C502E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 1 L0 BSplineCurve Cylinder",
        // ball-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CE57F3EDCD47D626"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 60 3 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["C23CF9067A3432F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 60 3 L0 BSplineCurve Plane",
        // ball-probes edge/face runs with a reused context: EF 7 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4783B019E7EE313F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 7 13 L0 Line BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 8 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["94F2CD68B691E8D5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 8 13 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 8 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["50729631543A5787"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 8 16 L0 Circle BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 8 4 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F46911D1800DB49B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 8 4 L0 Circle Torus",
        // ball-probes edge/face runs with a reused context: EF 9 11 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["088B49C4840E597E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 9 11 L0 BSplineCurve BSplineSurface",
        // ball-probes edge/face runs with a reused context: EF 9 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7CA4D37BCE01E2A7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-probes edge/face runs with a reused context: EF 9 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 23 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["0A6066D575781D4E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 23 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 23 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CD8B9D09B3F06E2C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 23 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 23 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["DEA2AC243918A93B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 23 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 25 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EDD73F88B8EA7A97"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 25 2 L0 Circle Torus",
        // ball-shift edge/face runs with a reused context: EF 28 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["FBF5DE737D6DB947"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 28 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 28 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["702A36CA5EB69B4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 28 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 28 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["284F76E910005154"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 28 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 29 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["691FF5BC13458A96"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 29 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 29 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0084E6954E0D0001"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 29 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 30 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF8D7182B1A9E7BE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 30 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 31 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B8F80BC68A088D3E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 31 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 33 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D2FA8FD4DA323761"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 33 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 33 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["D8FACF74A0855F8C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 33 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 34 14 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1F394423365A462B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 14 L0 BSplineCurve Cylinder",
        // ball-shift edge/face runs with a reused context: EF 34 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["904D8F15E7BEDAF5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 34 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["C1BC747042E06D48"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["669661B2D35965FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2686, boxes past a B-spline's knots (21f26b033): ball-shift edge/face runs with a reused context: EF 36 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 37 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6DE7F77CB310FC44"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 37 16 L0 BSplineCurve BSplineSurface",
        // ball-shift edge/face runs with a reused context: EF 38 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["9F11678194D4F857"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 38 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["EDE0519A6C29927B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 39 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["CDDB4AB1EFDA2ED5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 39 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 40 10 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["92D74F46B0A49F4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 40 10 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 40 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["B91A73982FB46AF6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 40 17 L0 BSplineCurve Sphere",
        // ball-shift edge/face runs with a reused context: EF 42 2 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["6DC24E04F10C39B8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): ball-shift edge/face runs with a reused context: EF 42 2 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 10 2 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9030DA49AB6F065D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 10 2 L0 Line BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4A0108F6E461ADC2"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs with a reused context: EF 10 45 L0 Line Torus",
        // bottle-probes edge/face runs with a reused context: EF 12 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DC9CE5CDC5B6ED1A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 12 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A40C4C6799E9780B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 12 49 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9F71AA9515CD336D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 12 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["1A1BFF0AFC399608"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 12 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["55CCF19BA941499B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 15 24 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["B99B8EFC0D02DFF4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 24 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 15 5 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["484E5F3B4F9CB6FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 5 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 15 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E02866FDC9946E85"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 15 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 17 11 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C3DE1317FC387147"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 11 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 17 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BEFF16146CB73D1C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 17 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F8DE1CE28D87686D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 17 45 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 18 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A872A3CB7B2DA688"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 18 18 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 2 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["D2F77A3774D44F59"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 2 59 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["7A0015F5AACB0A42"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 21 42 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["245547B36F0D2023"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 21 48 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1BF1EDF13DF2095B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 21 67 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["D99D1757B80D09B9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 67 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 21 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0C79404DD892B169"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 21 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0B0F115DB5F43D4B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 24 23 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["A5D929E64A52C253"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 23 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 24 31 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["847682A58898F63E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 31 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 24 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["FFFC1F407273B2EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 24 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C79B5ADB304D7E31"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 51 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["92A155ECDF315724"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 51 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 27 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["843ACB2F5F978B5C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 27 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["3F0B443E1B3FBD43"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 27 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 29 2 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9E79F81A98540C97"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 29 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 29 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["1C179BAC974D406C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 29 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 3 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["85B878C3CFD7892C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 3 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 30 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["B183085625D9CF90"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7FD0102A43CB2E17"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 30 27 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["714F489ADBD310D7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 27 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["261927C918882C59"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["331B5F85B8465E18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 30 48 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["11FDD95514536378"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 48 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 30 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["01E75C5B6BDA9A81"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 30 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["D933917758FFBA76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EEFF09F9DB390FB2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 30 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F413CD1F0AEBD3E1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 30 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5668BC57996C4B21"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): bottle-probes edge/face runs with a reused context: EF 31 11 L0 Line Torus",
        // bottle-probes edge/face runs with a reused context: EF 35 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3904190D334A7D4A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 35 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 35 32 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["92AD93DD7A811D71"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 35 32 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 35 64 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["9C33574D5101398E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 35 64 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 36 21 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["285D27C28138E8BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 36 21 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 36 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["4AD30963734CBE87"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 36 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 38 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C4B9CEE0DAB0A5F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 38 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 38 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["0E57FE9D3C42918A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 38 8 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 39 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["148ADB1AA8EFEE08"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C977F66C85A065C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 39 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8FCE459EAC63A01F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F542D138E4D6F52E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 39 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["EA54ABB30F57DCCE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 39 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["052C30891587FF93"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 39 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 41 42 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["68A13D8340E1F044"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 41 42 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 41 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BC893585F0E07380"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 41 8 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 42 30 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5AA628E3E41A65C7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 42 30 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 42 57 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A6A5093AD046E047"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 42 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 44 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9F9446328D8A52FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 44 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 44 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["63086A54EA68A1E4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 44 45 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 45 12 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["29DED8FCF6DEF3B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 12 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["073B3AC9E9C01C2A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 2 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 45 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5C793D88A8610901"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 33 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["11AE0A29EC139C4F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 33 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F511ACC6B3525179"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 45 60 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["33481631C83A36BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 65 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5C78F72E7BDF1FA9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 65 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 45 8 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["9EDA9C13EAE0DD8E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 45 8 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 47 2 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B53F185DFBDB991C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 47 2 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 47 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E76DBE761396C91B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 47 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 47 45 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E48C4C079438B0F7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 47 45 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 48 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["734E5272A792264F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 48 58 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6BF61A9B61D79916"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 48 58 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 50 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["41747FCEB286AD67"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 50 24 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 50 4 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["70C03E29F24349C5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 50 4 L0 Circle BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 51 1 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C7DE58D2E04E3A9D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 1 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 16 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["433DB6FF7E65C87E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 16 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["DC9851FDA9E8A4D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6DA5AAD54006BFA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["214EBFB437B8702C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["A6ADA743C955105C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 51 49 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["D759AD3CFD2F12AA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 49 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 62 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["50F401E4E47555AB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 62 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["BFD656F8AA646904"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 51 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 53 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["433943987DDF6CD9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 53 59 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 54 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["0E89BFAB3F630E66"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 15 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 54 25 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B91917F0047B1846"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 25 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 54 29 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0A014361071E8B2F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 29 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 54 57 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["97D9E2C8C44E18AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 54 57 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 57 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["EFF5FB31B464958D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 57 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["E039368F2BFA598B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 57 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["773880C1E4ED40DE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 57 69 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["6E598DB79041D15D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 57 69 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 59 59 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["6A54EC6EEA690F58"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 59 59 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 59 8 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["9260A33A140EBBB4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 59 8 L0 Circle Torus",
        // bottle-probes edge/face runs with a reused context: EF 6 28 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E98D070BFEB3196B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 28 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 6 56 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1D186B9737C32EA9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 56 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 6 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["24827BD0D60E418C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 6 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F4CEC75748330AF4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 11 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["44BD789056806656"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 60 32 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["8304C910EB7E984A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 32 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["D805E67FEC270D60"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 37 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 60 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C3A6ECC85CBE38CC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 4 L0 BSplineCurve BSplineSurface",
        // bottle-probes edge/face runs with a reused context: EF 60 43 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A53973D757CD349A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 43 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 60 52 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["91B623FB0BB472BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 52 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 60 59 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["DC3EA8DFC1093C9C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 59 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 64 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["F636643B11934F87"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 64 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 60 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CBD4CBD3897B8279"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 60 7 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 17 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["99DD3599561F28DE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 17 L0 BSplineCurve Sphere",
        // bottle-probes edge/face runs with a reused context: EF 9 20 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8309E02DF9231902"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 20 L0 BSplineCurve Plane",
        // bottle-probes edge/face runs with a reused context: EF 9 42 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["829065E78BAD8645"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 42 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["8F25A357D75B7EE4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus",
        // bottle-probes edge/face runs with a reused context: EF 9 60 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7A8E6F33809CAF72"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 60 L0 BSplineCurve Cylinder",
        // bottle-probes edge/face runs with a reused context: EF 9 7 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["259E61AB2F749249"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-probes edge/face runs with a reused context: EF 9 7 L0 BSplineCurve Cylinder",
        // bottle-self edge/face runs with a reused context: EF 13 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["594741A8F36B0F2F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 13 24 L0 Circle Torus",
        // bottle-self edge/face runs with a reused context: EF 18 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["29AC57CD5F6D1CD5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 18 2 L0 BSplineCurve BSplineSurface",
        // bottle-self edge/face runs with a reused context: EF 85 24 L0 Circle Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AC6634CA77A68767"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-self edge/face runs with a reused context: EF 85 24 L0 Circle Torus",
        // bottle-shift edge/face runs with a reused context: EF 10 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["645FFC67935B805F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 10 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 10 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["6ADF77898DB9BCC7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 10 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 18 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["FB5D3E3F2E2DE908"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 18 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 18 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["C4EDC788036966F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 18 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 6 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["56731CF5E664E6C6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 6 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 6 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["70A291214ACBDE0D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 6 45 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 8 54 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["307196F805220617"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 8 54 L0 BSplineCurve Cylinder",
        // bottle-shift edge/face runs with a reused context: EF 9 11 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["BFBA974276FC9827"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 9 11 L0 BSplineCurve Torus",
        // bottle-shift edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["5069228C389577EA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): bottle-shift edge/face runs with a reused context: EF 9 45 L0 BSplineCurve Torus",
        // crankarm-probes edge/face runs with a reused context: EF 1 13 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C212BD290C2E7579"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 1 13 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 11 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["851384E825A6F7AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 11 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4BEFA09042B65248"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["80F35BB88C94FB23"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 12 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B8B76716AC29D109"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 12 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D030B4F8A9DABF5F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["156902D4D2B76CA1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 12 51 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F91063B64FAA9335"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 51 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 12 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["35866A3EC827B3FA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 12 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 13 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8CF8D94A54CF8D5F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 13 20 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 15 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F96E540C7CB99690"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 16 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 15 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["99A2FE7A1C69F024"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 15 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["001990D2552E5F0D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 15 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1495F7AFA39A3F59"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 16 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 17 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FF63F081B37069AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 17 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 18 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["502209E94407676D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6B43775846497A7D"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 18 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["AAAC3F1F0FF0879C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 18 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B5F3347FBEEFF4B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 18 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 2 40 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9774C4CDB76BB603"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 2 40 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 20 16 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B532FD13C1120C6E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 20 16 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 20 22 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BA20AEBF8A01172C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 20 22 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["50F6D8309E69AE4E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 14 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 21 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B03A3E12478C6F82"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 21 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1E3E683B04D62D83"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 21 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8584952E04D3B72D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 21 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 23 20 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DB9372ACCA02DA26"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 23 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E9710CAB7A64214A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 24 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B9D5576B61C7B7BE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 24 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7D369E96D4A2DE6D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 24 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6AA4FD872907B4ED"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 24 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 25 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B6FE6CB0B1D7C691"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 25 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 25 40 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FF65C4450C778327"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 25 40 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 25 45 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["94BB930D218352DE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 25 45 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 26 46 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9589A3F8A9DC0823"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 26 46 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F5213A6ABF7C33A9"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 27 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1AC7E505785D180F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["470C3816ADE87D30"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 27 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CEA258D3B4F83AEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 27 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C2F2662FCE50A639"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 29 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 29 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A5A53B1F4350C58A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 29 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 29 43 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9D03790AE3642767"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 29 43 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 3 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["88B4E6CEBCB0A608"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 3 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A2B481AE56E32DC0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 3 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["3050F846CE4E0CFA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 3 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B8253E88EC83D5AE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 3 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["82ACC47346736360"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 3 40 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["449AB2A62D2AF3BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 40 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 3 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3F576B45E41675C5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 3 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7494FDEE92F06434"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 3 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 30 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3563170386002452"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 30 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EC8017E58055A70C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 30 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["84B76DDCB2DD5439"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 30 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7D0A4C9C7E1613CC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 30 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["94AF593964342419"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 32 20 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["297B3E1F664A4DE6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 20 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 32 33 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["435DD7D13A09CA78"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 33 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 32 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D2F135683FBFC0F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 32 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 33 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["468E5797A4ABF5BB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 33 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["A433729500083CFD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 33 38 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["082EB2BC0CB6EB47"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 38 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 33 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B514903183FBF993"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 33 49 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F70EAA10A5275780"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 33 49 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 34 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4BFB1A43F1D322FC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 34 43 L0 Line Cone",
        // crankarm-probes edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["ADAB81B2D153E9F3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 36 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3A2F7407649E2ED8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 36 25 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["1C8AF8E2C1139CA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 25 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 36 32 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["8E8A438E2F8ADCE7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 36 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 38 47 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B5CA97A9FFFF997E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 38 47 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 38 52 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["3D9F0B52F86809D8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 38 52 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5673BB732C040E95"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 39 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["034592633265735A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 39 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["9C515EC8F618C747"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 39 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["913976391FFEA17F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 39 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EA18E5F1351067FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E25C40D0B74DDA4A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["693121E5F35AE5FD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 39 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["0E872B2C5F4A18DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 5 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 39 52 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["567A7D41DD1A4388"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 39 52 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 4 16 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DA0DB4CC6D6048B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 4 16 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 41 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8CCF806A0766E2DD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 41 42 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 42 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["B719F778092B668C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 42 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["38D24DE1FD47CF5E"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 42 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 42 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8CD95759379FB4E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 42 20 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 42 35 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["544201A8FC2763D9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 42 35 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 44 36 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6D6474E9836BECF0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 44 36 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 44 52 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E00705DACE2591EB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 44 52 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 45 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8B25119F99BA333A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["CAD554EAB56FC910"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 45 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 21 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["F5CD5BAD303BCD2F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 21 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 45 32 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["119B74BD3455BBF7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 32 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 45 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["A756103A107030B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 45 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 47 17 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["18A362A9A1260F28"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 47 17 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 48 11 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FAD505CCEBF78C5C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 48 11 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 48 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["7D8147219BDAF885"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 48 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 49 17 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DE5E252005AC361F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 49 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 49 39 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5EC9C4B213B6BF1E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 49 39 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 49 47 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["64878B6EB0709CA3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 49 47 L0 Line Cone",
        // crankarm-probes edge/face runs with a reused context: EF 5 41 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BA74637AE7E7C745"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 5 41 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 50 31 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["652F94C6D6A6962B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 50 31 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 19 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5D1AB4F6D7052F28"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 19 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 51 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["4F65DC944196C01E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 51 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8FE5A5830F6FED16"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["74BA40D1B236D938"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["749AAE5115DA01BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 51 9 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["8F7EF3FE7DAB9536"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 51 9 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 54 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["17CCC8BF897A1EB4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 13 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 54 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["627FE79899AFE7DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 54 23 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["71A5BF81DCF00F02"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 23 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 54 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CB79E9A72C1E4956"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 54 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["05A08709E68C9BAB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 54 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["EF01E034287B7BAA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 54 50 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["041B64E9F3CBB08A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 50 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 54 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["31160C19EB4E24BF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 54 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 56 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B1ED98A911728749"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 56 13 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["200A9EA103DAEDCF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["B372F47D537C5C7E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 2 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 57 34 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6215E02D41D93093"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 34 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["549A17E9DB3D535C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 39 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 57 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["CE90004B3CAFDC76"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 44 L0 BSplineCurve Cone",
        // crankarm-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["99EA67784F80EF14"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 57 8 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 6 18 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EAC4BDB895D9DE1A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 18 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 6 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["582FBEE288D4D4FF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 6 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F387FE7AD072990B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 36 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 6 4 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["147A4526DFB31F3D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 4 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 6 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["4E401C3FE38B2FFB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 6 42 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 10 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4E8EBE7633AD23E1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 10 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["82B930C7CFA9E3BD"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of decision 2950, analytic loose boxes enclose their arcs (41aa2c690): crankarm-probes edge/face runs with a reused context: EF 60 15 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["2B1FFB7F657D1AA8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 26 L0 BSplineCurve Cylinder",
        // crankarm-probes edge/face runs with a reused context: EF 60 31 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F384C5AB51D73354"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 31 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F2053AB55B53C399"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 41 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 60 46 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DAEFE658B70E056C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 60 46 L0 BSplineCurve BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 17 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1135EA05BDCC7561"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 17 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 36 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E8133DA83DADA0B5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 36 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 46 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["25760E735E0E2682"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 46 L0 Line BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 7 51 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2F99B27740662480"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 7 51 L0 Line Cone",
        // crankarm-probes edge/face runs with a reused context: EF 8 45 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["262F7A3F7E00056D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 8 45 L0 Circle BSplineSurface",
        // crankarm-probes edge/face runs with a reused context: EF 8 51 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["464A2A302E21E95C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 8 51 L0 Circle Cone",
        // crankarm-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["4264FB4CE17372B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 30 L0 BSplineCurve Plane",
        // crankarm-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6C121CABAE90E516"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-probes edge/face runs with a reused context: EF 9 45 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 101 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["98F76FB9DCCB12AB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 101 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 101 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["95CBA6AA7DBD48D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 101 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 108 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EC14CF4AAD3034B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 108 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9A911FE18053690A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 108 36 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0FD810E6A2279F50"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 108 36 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 110 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8A6142AFFA8554B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 110 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 110 33 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["41DA65683732774E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 110 33 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 112 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["68A9A9C5D14DF9EC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 112 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 115 45 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F94CE9D5D9993814"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 115 45 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 116 44 L0 BSplineCurve Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F1D7A4A853F8CBDE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 116 44 L0 BSplineCurve Cone",
        // crankarm-shift edge/face runs with a reused context: EF 117 36 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["BD5F63C8A7DB00F8"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 117 36 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 118 33 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0A839F6A447065F2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 118 33 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 119 13 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D1A76C1DAB567676"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 119 13 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 119 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EF35FA1E4963C0F0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 119 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 119 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3DAE3E55C657951A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 119 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 121 3 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["9BF9D67CA0F6850B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 121 3 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 129 31 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9FA9FE4D3CE18C6F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 129 31 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 129 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9BFF6712539C60E0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 129 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 131 44 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B7D7F318F53C78B3"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 131 44 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 134 31 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6CE53F8E69F6C571"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 134 31 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 135 34 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2EEE1E618CACE696"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 135 34 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 135 42 L0 Circle BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D875E79BAC4AFB1F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 135 42 L0 Circle BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 15 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6251E14D1CF40A31"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 15 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 16 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["F847D002832A6C3D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 16 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["72C3BC0DD410C874"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 18 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["5EC976BF81289CDA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 18 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 3 42 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["37A75703FD2AAE1F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 42 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 3 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0B0D7E43BE72A634"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 43 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 3 45 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8F536F12A380C2A4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 3 45 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 44 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["CF1F61497501DA2A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 44 13 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["7965B134BD42CD35"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 45 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 46 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7FC841292CFB911B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 46 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 48 20 L0 Line BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8B610A391C97E1AC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 48 20 L0 Line BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 49 27 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["E4ACFC03E371DA04"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 49 27 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 5 43 L0 Line Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["EAAC10DC08B69E26"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 5 43 L0 Line Cone",
        // crankarm-shift edge/face runs with a reused context: EF 50 24 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["94DF98ADC4078864"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 50 24 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 50 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["ABBCEED3858AA0D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 50 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 52 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["6E8BC2699F26C75A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 52 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 55 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["1C0ADB4D2D21CEAA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 55 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 55 20 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["41CA013FC9BFE593"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 55 20 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 56 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["19320F54BF70CCCF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 56 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 60 5 L0 BSplineCurve Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["3407000437670EAF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 60 5 L0 BSplineCurve Cylinder",
        // crankarm-shift edge/face runs with a reused context: EF 79 16 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DB7956F24473D84B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 79 16 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 80 30 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["EC2E5AF11735EA42"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 80 30 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 81 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5E5381F1EB0C0F18"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 81 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 86 15 L0 Ellipse Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["5F1D1E2D54987E41"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 86 15 L0 Ellipse Plane",
        // crankarm-shift edge/face runs with a reused context: EF 88 37 L0 BSplineCurve Plane: the curve/surface extrema's nearer pair (lane GCS)
        ["FDBDB126E3E004FE"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 88 37 L0 BSplineCurve Plane",
        // crankarm-shift edge/face runs with a reused context: EF 89 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9BFD4F39D47B9BC5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 89 17 L0 BSplineCurve BSplineSurface",
        // crankarm-shift edge/face runs with a reused context: EF 91 17 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["2E20DA040F0B83DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): crankarm-shift edge/face runs with a reused context: EF 91 17 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 102 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0C34C9E583863439"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 102 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 103 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E91BF80F6CA08EEF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 103 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["97B039E4546F5AC2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 2 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E7FA9C26F4E00B77"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 4 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["31C650A1448E559A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 17 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8877504215A2748E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 17 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 19 42 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["05F9D6E7BC6D5993"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 19 42 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 19 44 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["B557351BA63A1051"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 19 44 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 21 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["DBD45CCCAD7DE954"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 21 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 23 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["79215163A2008DC1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 23 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 24 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["3950447D213341A4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 24 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 41 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["9C7A6A737484E366"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 41 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 44 41 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["AE401534B52A35DA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 44 41 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 45 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["39C9D8FF36E11FAC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 45 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 46 6 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["164F8E0B4FD45F4A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 46 6 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 83 13 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FC3EBE3FF1709FF6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 83 13 L0 BSplineCurve BSplineSurface",
        // hammer-shift edge/face runs with a reused context: EF 84 39 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5A9B14DDBE77135F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): hammer-shift edge/face runs with a reused context: EF 84 39 L0 BSplineCurve BSplineSurface",
        // pumpnut-shift edge/face runs with a reused context: EF 16 13 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A24968D8CA7255F6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 16 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 30 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["CA905C1E7F1EE7D4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 30 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 30 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["32F2C988C5F1A9C5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 30 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 31 17 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["ED08DA19D33785B7"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 31 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 31 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["6D4894F6E3B9C17A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 31 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 31 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D554A9CD68C4985F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 31 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 17 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["8835FDE96B0CE0E2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 17 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 20 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9B46A36492381C01"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 20 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 5 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["68F8BEF84144070C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 5 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 33 6 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["FE316F5DAFB8DD2D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 33 6 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 39 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["86D40FD7F73E69CA"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 39 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 39 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["7496127396BF8444"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 39 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 40 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["734A33179CDACA54"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 40 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 41 2 L0 Line Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["3F8BDCFC9245B60E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 41 2 L0 Line Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 42 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["E79053A800F2A5AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 42 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 42 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["C2133ED947264F34"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 42 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 42 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["AADB26D612E94C6F"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 42 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 43 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["B09E4E66B91D18B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 43 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 45 21 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2D7B327EA2A76C38"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 45 21 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 45 9 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9550A8A161082CA6"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 45 9 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 46 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["A09EAE07E1319A9B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 46 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 46 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4D840209537C64F5"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 46 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 48 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["BEF38C6DC5C59F72"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 48 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 49 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F7338A8CB6D68621"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 49 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 49 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["CDC76C11A4CF6B89"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 49 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["29378D2A50528606"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["D01B5DB1C5CDF219"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 51 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6F97991F1C6E5A7A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 51 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 52 10 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["86D13F6C3DC2989B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 10 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 52 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9ED89DB46E8F4AF9"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 52 2 L0 Hyperbola Torus: the curve/surface extrema's nearer pair (lane GCS)
        ["B55BAF933AEA68AD"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 52 2 L0 Hyperbola Torus",
        // pumpnut-shift edge/face runs with a reused context: EF 53 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["CBC7A2D7D1EAA0F4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 53 16 L0 Hyperbola Cylinder: the curve/surface extrema's nearer pair (lane GCS)
        ["6B1DF08092F64664"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 16 L0 Hyperbola Cylinder",
        // pumpnut-shift edge/face runs with a reused context: EF 53 22 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["F4849182B9083044"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 22 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 53 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["0DFC1451773036B1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 53 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 55 13 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["02B578CACEAB4BFC"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 55 13 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 55 14 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["DE5A1902F23D44B2"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 55 14 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 55 24 L0 Hyperbola Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["9A395E9A5F38AB0A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 55 24 L0 Hyperbola Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 13 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["1AB65C0AF32A3E85"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 13 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["99C2BF3FF09E4C91"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 61 23 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["C829AC29DB28144D"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 61 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 63 17 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["4CE128AB72C8E8FB"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 63 17 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 64 10 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["920860C15ED635CF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 64 10 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 64 22 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["5DB3CD5B5D93984B"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 64 22 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 65 23 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["2D97D9529983413E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 65 23 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 65 24 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["36080AB9963E77D1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 65 24 L0 Circle Cone",
        // pumpnut-shift edge/face runs with a reused context: EF 66 24 L0 Circle Cone: the curve/surface extrema's nearer pair (lane GCS)
        ["53A99B0B1EAE7832"] = "lane GCS's nearer pairs (fix/extcs-far-feet): pumpnut-shift edge/face runs with a reused context: EF 66 24 L0 Circle Cone",
        // shell1-self edge/face runs with a reused context: EF 106 39 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["E9AB0C85E62FF74A"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 106 39 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 111 40 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["14621E4D62C4CD58"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 111 40 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 135 55 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["41C1086874BF3948"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 135 55 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 208 97 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["F69BFAA36B3D8E4D"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 208 97 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 214 95 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0F72D771AFAB76AF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 214 95 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 47 21 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["FA54B448B06BA416"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 47 21 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 65 73 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["5F6988709E7ED4B8"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): shell1-self edge/face runs with a reused context: EF 65 73 L1 BSplineCurve BSplineSurface",
        // shell1-self edge/face runs with a reused context: EF 94 30 L1 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["D3F6595D8C4528EF"] = "lane GCS's nearer pairs (fix/extcs-far-feet): shell1-self edge/face runs with a reused context: EF 94 30 L1 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 12 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["445AA87FC6AC0FC1"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 12 1 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 12 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["99CE363B68A43B42"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 12 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["0FE6E999D6880328"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 15 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 16 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["79A3210168C35E9E"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 16 2 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["521D2FC2643BB921"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 16 5 L0 BSplineCurve Sphere",
        // topcover-self edge/face runs with a reused context: EF 2 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["06FBA072BE6E7569"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 2 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 5 7 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["20CAD043C3818199"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 5 7 L0 BSplineCurve BSplineSurface",
        // topcover-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve Sphere: the curve/surface extrema's nearer pair (lane GCS)
        ["09C120FAF5FBBF79"] = "lane GCS's nearer pairs (fix/extcs-far-feet): topcover-self edge/face runs with a reused context: EF 6 1 L0 BSplineCurve Sphere",
        // wing-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["7050614290CFB749"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 10 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 12 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8F87EED82E2DFFF0"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 12 4 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 2 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["C491FDEB4461BD96"] = "lane GCS's nearer pairs (fix/extcs-far-feet) on top of lane EXT's nearer feet (fix/extps-far-feet): wing-self edge/face runs with a reused context: EF 2 2 L0 BSplineCurve BSplineSurface",
        // wing-self edge/face runs with a reused context: EF 4 4 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8A8E63529CF25986"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-self edge/face runs with a reused context: EF 4 4 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 1 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["EC79A3B373A47177"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 1 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["6EA50CE64BC0D33C"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 11 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["52BBB542E10E63B4"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 13 2 L0 BSplineCurve BSplineSurface",
        // wing-shift edge/face runs with a reused context: EF 7 2 L0 BSplineCurve BSplineSurface: the curve/surface extrema's nearer pair (lane GCS)
        ["8DCA6E0F1C252090"] = "lane GCS's nearer pairs (fix/extcs-far-feet): wing-shift edge/face runs with a reused context: EF 7 2 L0 BSplineCurve BSplineSurface",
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
