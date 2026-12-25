// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;
using System.Globalization;
using Kerf.Kernel.TestHarness;
using Xunit.Abstractions;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// Milestone 2 of phase 7 (unit 7X; plan 1.5 and section 5): every healing, offset, draft and feature call
/// build123d.NET's tests make (<see cref="Build123dPhase7Capture"/>), replayed on the port from native's input bytes and
/// compared as unit 6M compared the Booleans: the exception (by OCCT's type) and the status (IsDone and Error, the draft's
/// status and problematic shape, the feature's status); the result as BRep text (the Free column masked), then canonically
/// where native's own result varies from run to run (five more native runs, on operands at other heap addresses), or
/// attributed; the history (<c>Generated</c>, <c>Modified</c>, <c>IsDeleted</c> of every vertex, edge and face of the
/// operands, as sets of the result's sub-shapes; SplitShape's Left and Right); and then build123d.NET's finishing step
/// (Hollow's solid of two shells and its Fix, Offset3D's FORWARD solid, the Offset operation's Fix, the Thicken
/// operation's Clean, ExtrudeTaper's validity check, SplitByPerimeter's sewing of each side) run on native's result in
/// both. The port's operands are frozen (a caller's) and checked unchanged, and its results frozen. Native's replay of
/// each call and its finishing step must give build123d.NET's own result (sub-shape counts, volume and area to nine
/// digits) or its failure, which checks the transcription. The fillets and chamfers (the unit's second part) are compared
/// geometrically: <c>Build123dPhase7OracleTests.Blend.cs</c>.
/// </summary>
public sealed partial class Build123dPhase7OracleTests(ITestOutputHelper output) : IDisposable
{
    private readonly ShapeFixOracleRun myRun = new(output, "b3d7");

    private const double Build123dTolerance = 1e-6; // build123d.NET's Constants.Tolerance

    public void Dispose() => myRun.Dispose();

    /// <summary>Calls whose result is canonically identical only, where native repeats itself, by name, with the cause.</summary>
    private static readonly (string Prefix, string Cause)[] s_attributed = [];

    // The histories that differ, each with its cause. Decision 2763 (816b95c18..8a924d7cc; recorded as known on Windows, decision
    // 2994): the offset's history names the caller's faces it keeps as walls, which native's leaves out. Decisions 74001 to
    // 74003: the edges and vertices a fillet, a chamfer, a draft or a round offset kept or moved, which native leaves out or
    // calls deleted; the test proves each before it is looked for here. Each is listed by the hash of its whole text, every
    // history line that differs (KnownDifferences); the words are beside each
    private static readonly Dictionary<string, string> s_keptWalls = new(StringComparer.Ordinal)
    {
        // FaceTests.Thicken: square, normal down [Thicken]: the kept walls named modified (decision 2763): line 1:
        // '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' / '4:G[16]M[6r]'; line
        // 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line
        // 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["2301A8BD3B0F1BBB"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // FaceTests.Thicken: wave surface [Thicken]: the kept walls named modified (decision 2763): line 1: '1:G[20]M[]' /
        // '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' / '4:G[16]M[6r]'; line 4: '5:G[18r]M[]'
        // / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line 7: '8:G[24]M[]'
        // / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["CCE65A10837A5251"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // InputsUnchangedTests: hollow [Hollow]: canonically the kept walls named modified (decision 2763): line 1:
        // '3:G[1F917A259C9F7938088C569F7F2A279D]M[]' /
        // '3:G[1F917A259C9F7938088C569F7F2A279D]M[0E8205D2B106396BF8FF5E91A6ED0EF7r]'; line 2:
        // '5:G[831B0AA7B60817938C3B60E072B2CADAr]M[]' /
        // '5:G[831B0AA7B60817938C3B60E072B2CADAr]M[52ADC8094211A57B1245A6B3320D8F27]'; line 3:
        // '6:G[9C263D020714EA3E3461A500EDE05207r]M[]' /
        // '6:G[9C263D020714EA3E3461A500EDE05207r]M[VC014000000000000C0140000000000004014000000000000r]'; line 5:
        // '8:G[A2BEB003CF8BF201FC932FDFE2DEF4E7r]M[]' /
        // '8:G[A2BEB003CF8BF201FC932FDFE2DEF4E7r]M[9091E7E83288E9EDF5B90D17B8256B4D]'; line 6:
        // '9:G[2F05D578A435DFDBE94554F398920AFBr]M[]' /
        // '9:G[2F05D578A435DFDBE94554F398920AFBr]M[VC01400000000000040140000000000004014000000000000r]'; line 7:
        // '10:G[73897EC31482C7ABA6DF4F75B784CD34]M[]' /
        // '10:G[73897EC31482C7ABA6DF4F75B784CD34]M[20A7C47455C4B73F1ED70C554E28DEA3r]'; line 10:
        // '13:G[40EC034708DE00599074F945A33B8617r]M[]' /
        // '13:G[40EC034708DE00599074F945A33B8617r]M[92A507E28FE370CC12D14274D81C01ED]'; line 11:
        // '15:G[51259CA25FD62BD5482E72B95E431983]M[]' /
        // '15:G[51259CA25FD62BD5482E72B95E431983]M[F02203C3E56E9AEEF214E4EC141B0DB4r]'; line 12:
        // '16:G[FB86F128C533533124EAA542BCB09252r]M[]' /
        // '16:G[FB86F128C533533124EAA542BCB09252r]M[V4014000000000000C0140000000000004014000000000000]'; line 14:
        // '18:G[1E7991E0FD44E3E00390B9C6F731F768r]M[]' /
        // '18:G[1E7991E0FD44E3E00390B9C6F731F768r]M[0E04A0DCAE4417CFBC01FE418AC52E13r]'; line 15:
        // '19:G[0970AFDC9357264FBE89DFABD8BBCBB3r]M[]' /
        // '19:G[0970AFDC9357264FBE89DFABD8BBCBB3r]M[V401400000000000040140000000000004014000000000000]'; line 16:
        // '20:G[E96654759793AA179D309F04E64E0528r]M[]' /
        // '20:G[E96654759793AA179D309F04E64E0528r]M[F211B830B6D26835DCE629C45F27BCEA]'; line 19:
        // '23:G[162B65E3696EA592E5A3A12443B1D4D3]M[]' /
        // '23:G[162B65E3696EA592E5A3A12443B1D4D3]M[2B0EBD78063CF2A31252A58511D9115Er]'; line 21:
        // '26:G[1D95468E3571877E21ED9B37CCB856B2]M[]' /
        // '26:G[1D95468E3571877E21ED9B37CCB856B2]M[CE6C3F044FFF8AAD232DB11FB471FF8Br]'; line 22:
        // '27:G[49DDC1D9C3278ACDBCCB6F98EBBD784Fr]M[]' /
        // '27:G[49DDC1D9C3278ACDBCCB6F98EBBD784Fr]M[98E63751324DCFADA015F7D60D147D5C]'; line 24:
        // '30:G[C5D30ACB0652422ED3BB915A8A980C09]M[]' /
        // '30:G[C5D30ACB0652422ED3BB915A8A980C09]M[4AFA958B60D2BCB07096B48773886A38]'
        ["79EAEE74137DCDED"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // InputsUnchangedTests: thicken face 0 [Thicken]: the kept walls named modified (decision 2763): line 1: '1:G[20]M[]'
        // / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' / '4:G[16]M[6r]'; line 4:
        // '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line 7:
        // '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["DB17781F9FDF43BD"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsGenericTests.Offset: BoxOffsetWithOpening >> [Offset3D]: the kept walls named modified (decision 2763):
        // line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[46r]M[]' / '5:G[46r]M[19]'; line 3: '6:G[40r]M[]' /
        // '6:G[40r]M[18r]'; line 5: '8:G[41r]M[]' / '8:G[41r]M[22]'; line 6: '9:G[42r]M[]' / '9:G[42r]M[23r]'; line 7:
        // '10:G[48]M[]' / '10:G[48]M[24r]'; line 10: '13:G[51r]M[]' / '13:G[51r]M[3]'; line 11: '15:G[53r]M[]' /
        // '15:G[53r]M[5r]'; line 12: '16:G[37]M[]' / '16:G[37]M[6]'; line 14: '18:G[36]M[]' / '18:G[36]M[8r]'; line 15:
        // '19:G[38r]M[]' / '19:G[38r]M[9]'; line 16: '20:G[55]M[]' / '20:G[55]M[10]'; line 19: '23:G[58]M[]' /
        // '23:G[58]M[13r]'; line 21: '26:G[39r]M[]' / '26:G[39r]M[17r]'; line 22: '27:G[61r]M[]' / '27:G[61r]M[27]'; line 24:
        // '30:G[43]M[]' / '30:G[43]M[30]'
        ["FAD7144E589A1D82"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsGenericTests.Offset: BoxOffsetWithOpening top [Offset3D]: the kept walls named modified (decision 2763):
        // line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[46r]M[]' / '5:G[46r]M[19]'; line 3: '6:G[40r]M[]' /
        // '6:G[40r]M[18r]'; line 5: '8:G[41r]M[]' / '8:G[41r]M[22]'; line 6: '9:G[42r]M[]' / '9:G[42r]M[23r]'; line 7:
        // '10:G[48]M[]' / '10:G[48]M[24r]'; line 10: '13:G[51r]M[]' / '13:G[51r]M[3]'; line 11: '15:G[53r]M[]' /
        // '15:G[53r]M[5r]'; line 12: '16:G[37]M[]' / '16:G[37]M[6]'; line 14: '18:G[36]M[]' / '18:G[36]M[8r]'; line 15:
        // '19:G[38r]M[]' / '19:G[38r]M[9]'; line 16: '20:G[55]M[]' / '20:G[55]M[10]'; line 19: '23:G[58]M[]' /
        // '23:G[58]M[13r]'; line 21: '26:G[39r]M[]' / '26:G[39r]M[17r]'; line 22: '27:G[61r]M[]' / '27:G[61r]M[27]'; line 24:
        // '30:G[43]M[]' / '30:G[43]M[30]'
        ["2466A7545FF545B8"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenBoth face 0 sign -1 [Thicken]: the kept walls named modified (decision 2763):
        // line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["BA9CC2BF09191544"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenBoth face 0 sign 1 [Thicken]: the kept walls named modified (decision 2763):
        // line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["3EFD050E0EDB2DDD"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenFaces rounded rectangle face 0 [Thicken]: the kept walls named modified
        // (decision 2763): line 1: '1:G[28]M[]' / '1:G[28]M[3]'; line 2: '3:G[25r]M[]' / '3:G[25r]M[5r]'; line 4:
        // '5:G[26r]M[]' / '5:G[26r]M[7]'; line 5: '6:G[30]M[]' / '6:G[30]M[8]'; line 6: '7:G[31]M[]' / '7:G[31]M[9r]'; line 7:
        // '8:G[32]M[]' / '8:G[32]M[10]'; line 9: '10:G[34]M[]' / '10:G[34]M[12]'; line 11: '12:G[36]M[]' / '12:G[36]M[14]';
        // line 12: '13:G[37]M[]' / '13:G[37]M[15r]'; line 13: '14:G[38]M[]' / '14:G[38]M[16]'; line 15: '16:G[40r]M[]' /
        // '16:G[40r]M[18r]'; line 16: '17:G[41]M[]' / '17:G[41]M[19r]'; line 17: '18:G[42]M[]' / '18:G[42]M[20]'
        ["1391A31FFDB8F6F8"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenFaces sphere face 0 [Thicken]: the kept walls named modified (decision 2763):
        // line 1: '1:G[3]M[]' / '1:G[3]M[11]'; line 2: '3:G[5r]M[]' / '3:G[5r]M[13r]'; line 3: '4:G[6]M[]' / '4:G[6]M[14r]';
        // line 4: '5:G[7]M[]' / '5:G[7]M[15]'; line 5: '6:G[8]M[]' / '6:G[8]M[16]'; line 6: '7:G[9]M[]' / '7:G[9]M[17]'
        ["608E1A95D4CB2910"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenSweptSurface both face 0 sign -1 [Thicken]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[16]M[]' / '4:G[16]M[6r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line 7:
        // '8:G[24]M[]' / '8:G[24]M[10]'
        ["4DDB5C15FD18F46C"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenSweptSurface both face 0 sign 1 [Thicken]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[16]M[]' / '4:G[16]M[6r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line 7:
        // '8:G[24]M[]' / '8:G[24]M[10]'
        ["6FF0B0BCA58F31A6"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenSweptSurface both face 1 sign -1 [Thicken]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 4:
        // '5:G[18r]M[]' / '5:G[18r]M[7]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line
        // 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["9CC693FE742FDA88"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenSweptSurface both face 1 sign 1 [Thicken]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 4:
        // '5:G[18r]M[]' / '5:G[18r]M[7]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line
        // 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["F49449D065CCB410"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenSweptSurface face 0 [Thicken]: the kept walls named modified (decision 2763):
        // line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line 7: '8:G[24]M[]' /
        // '8:G[24]M[10]'
        ["C51BCC0954BD8247"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // OperationsPartTests.Thicken: ThickenSweptSurface face 1 [Thicken]: the kept walls named modified (decision 2763):
        // line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 4: '5:G[18r]M[]' /
        // '5:G[18r]M[7]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["3684B4F315D1232A"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // Shape3DTests.Hollow: box open top and bottom [Hollow]: the kept walls named modified (decision 2763): line 1:
        // '3:G[42]M[]' / '3:G[42]M[20r]'; line 2: '5:G[44r]M[]' / '5:G[44r]M[19]'; line 3: '6:G[35r]M[]' / '6:G[35r]M[18r]';
        // line 4: '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[34r]M[]' / '8:G[34r]M[22]'; line 6: '9:G[36r]M[]' /
        // '9:G[36r]M[23r]'; line 7: '10:G[46]M[]' / '10:G[46]M[24r]'; line 8: '11:G[47]M[]' / '11:G[47]M[25r]'; line 9:
        // '12:G[48r]M[]' / '12:G[48r]M[26r]'; line 10: '13:G[57r]M[]' / '13:G[57r]M[3]'; line 11: '15:G[59r]M[]' /
        // '15:G[59r]M[5r]'; line 12: '16:G[38]M[]' / '16:G[38]M[6]'; line 13: '17:G[53]M[]' / '17:G[53]M[7r]'; line 14:
        // '18:G[39]M[]' / '18:G[39]M[8r]'; line 15: '19:G[40r]M[]' / '19:G[40r]M[9]'; line 16: '20:G[60]M[]' /
        // '20:G[60]M[10]'; line 17: '21:G[55r]M[]' / '21:G[55r]M[11]'; line 18: '22:G[54]M[]' / '22:G[54]M[12]'; line 19:
        // '23:G[61]M[]' / '23:G[61]M[13r]'; line 20: '25:G[52r]M[]' / '25:G[52r]M[15]'; line 21: '26:G[37r]M[]' /
        // '26:G[37r]M[17r]'; line 22: '27:G[63r]M[]' / '27:G[63r]M[27]'; line 23: '29:G[56]M[]' / '29:G[56]M[29r]'; line 24:
        // '30:G[41]M[]' / '30:G[41]M[30]'
        ["96CE22F4AF7030F9"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // ShellTests.Thicken: extruded rectangle [Thicken]: the kept walls named modified (decision 2763): line 1:
        // '2:G[38]M[]' / '2:G[38]M[3]'; line 2: '4:G[44]M[]' / '4:G[44]M[5]'; line 3: '5:G[41r]M[]' / '5:G[41r]M[6]'; line 4:
        // '6:G[36]M[]' / '6:G[36]M[7r]'; line 5: '7:G[43]M[]' / '7:G[43]M[8r]'; line 6: '8:G[42]M[]' / '8:G[42]M[9r]'; line 7:
        // '9:G[34r]M[]' / '9:G[34r]M[10]'; line 8: '10:G[40r]M[]' / '10:G[40r]M[11r]'; line 9: '11:G[35]M[]' /
        // '11:G[35]M[12]'; line 10: '12:G[45]M[]' / '12:G[45]M[13]'; line 11: '14:G[49]M[]' / '14:G[49]M[15r]'; line 12:
        // '15:G[48]M[]' / '15:G[48]M[16r]'; line 13: '16:G[50r]M[]' / '16:G[50r]M[17]'; line 14: '17:G[47r]M[]' /
        // '17:G[47r]M[18r]'; line 15: '18:G[51]M[]' / '18:G[51]M[19]'; line 16: '19:G[52]M[]' / '19:G[52]M[20]'; line 17:
        // '21:G[56]M[]' / '21:G[56]M[22r]'; line 18: '22:G[55]M[]' / '22:G[55]M[23r]'; line 19: '23:G[57r]M[]' /
        // '23:G[57r]M[24]'; line 20: '24:G[54r]M[]' / '24:G[54r]M[25r]'; line 21: '25:G[58]M[]' / '25:G[58]M[26]'; line 22:
        // '26:G[59]M[]' / '26:G[59]M[27]'; line 23: '28:G[62r]M[]' / '28:G[62r]M[29r]'; line 24: '29:G[61]M[]' /
        // '29:G[61]M[30]'
        ["350251EDBFB2FB51"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // SolidTests.OffsetOrientationTests: box -2 Intersection [Offset3D]: the kept walls named modified (decision 2763):
        // line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[46r]M[]' / '5:G[46r]M[19]'; line 3: '6:G[40r]M[]' /
        // '6:G[40r]M[18r]'; line 5: '8:G[41r]M[]' / '8:G[41r]M[22]'; line 6: '9:G[42r]M[]' / '9:G[42r]M[23r]'; line 7:
        // '10:G[48]M[]' / '10:G[48]M[24r]'; line 10: '13:G[51r]M[]' / '13:G[51r]M[3]'; line 11: '15:G[53r]M[]' /
        // '15:G[53r]M[5r]'; line 12: '16:G[37]M[]' / '16:G[37]M[6]'; line 14: '18:G[36]M[]' / '18:G[36]M[8r]'; line 15:
        // '19:G[38r]M[]' / '19:G[38r]M[9]'; line 16: '20:G[55]M[]' / '20:G[55]M[10]'; line 19: '23:G[58]M[]' /
        // '23:G[58]M[13r]'; line 21: '26:G[39r]M[]' / '26:G[39r]M[17r]'; line 22: '27:G[61r]M[]' / '27:G[61r]M[27]'; line 24:
        // '30:G[43]M[]' / '30:G[43]M[30]'
        ["0F5B738DCC4BD90A"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // SolidTests.OffsetOrientationTests: box 2 Arc [Offset3D]: canonically the kept walls named modified (decision 2763):
        // line 1: '3:G[4E1F937F324CFD03B4F962E1B5009111]M[]' /
        // '3:G[4E1F937F324CFD03B4F962E1B5009111]M[8B6D2F75A08EFC54E5AA93B7751DCC46r]'; line 2:
        // '5:G[8A5EB3059F0C385D52978C52C6BE71DEr]M[]' /
        // '5:G[8A5EB3059F0C385D52978C52C6BE71DEr]M[2DDF096D08B978BD45DD714E336B7604]'; line 3:
        // '6:G[0E7EAE15A6EB40D004B6B5FBC4553EEFr]M[]' /
        // '6:G[0E7EAE15A6EB40D004B6B5FBC4553EEFr]M[V000000000000000000000000000000004024000000000000r]'; line 5:
        // '8:G[D6668440547F332639529C8E123C3B6Br]M[]' /
        // '8:G[D6668440547F332639529C8E123C3B6Br]M[61F3D9DB657BDD2957FCFF6E54DB50D2]'; line 6:
        // '9:G[1136B29E98401E1D1AB5CF6BB556FFCEr]M[]' /
        // '9:G[1136B29E98401E1D1AB5CF6BB556FFCEr]M[V000000000000000040340000000000004024000000000000r]'; line 7:
        // '10:G[1552089FDAD0F4A3C516386E7647D8CD]M[]' /
        // '10:G[1552089FDAD0F4A3C516386E7647D8CD]M[D6168B3BF9B900F01D9162F4970634C0r]'; line 10:
        // '13:G[B27A9F77847A41CE9F9E1CE76C2CC44Fr]M[]' /
        // '13:G[B27A9F77847A41CE9F9E1CE76C2CC44Fr]M[79FEF182AB35DF0AD162285E0434564F]'; line 11:
        // '15:G[5464C7719CE376EDBF3F28D54AA166DD]M[]' /
        // '15:G[5464C7719CE376EDBF3F28D54AA166DD]M[517E06BD24766F3E4CCEDC97A4E9513Br]'; line 12:
        // '16:G[7C1A83047CA8CA6479D7C285F9901A7Ar]M[]' /
        // '16:G[7C1A83047CA8CA6479D7C285F9901A7Ar]M[V403E00000000000000000000000000004024000000000000]'; line 14:
        // '18:G[4F5B00609D0F4F61DBF00420FBD25741r]M[]' /
        // '18:G[4F5B00609D0F4F61DBF00420FBD25741r]M[DFBA13876666E15392FB1364F8D5215Er]'; line 15:
        // '19:G[15ACF747A5E032CED7AE399E69918273r]M[]' /
        // '19:G[15ACF747A5E032CED7AE399E69918273r]M[V403E00000000000040340000000000004024000000000000]'; line 16:
        // '20:G[F74F038DDB6DFD0DA43C17F566B75C66r]M[]' /
        // '20:G[F74F038DDB6DFD0DA43C17F566B75C66r]M[CDF93D20C9F97C8B3AEE51EE4E92C729]'; line 19:
        // '23:G[23EADD1ED65C7AC1EE30BCF99D4B60FE]M[]' /
        // '23:G[23EADD1ED65C7AC1EE30BCF99D4B60FE]M[7676E9CB164ECD42B18E76D8D04890CCr]'; line 21:
        // '26:G[5960DE6853612F93CBF0DF871F6DA879]M[]' /
        // '26:G[5960DE6853612F93CBF0DF871F6DA879]M[F4ABFAA53A69E9511849F63A06CA58CEr]'; line 22:
        // '27:G[6798160F183F725411AFC1C5BA7675DDr]M[]' /
        // '27:G[6798160F183F725411AFC1C5BA7675DDr]M[0B6C3E091E259D24EDF34395AC47E983]'; line 24:
        // '30:G[49C56B2D792D4BB5E6256747058A4865]M[]' /
        // '30:G[49C56B2D792D4BB5E6256747058A4865]M[5C6B2E208FB6D8A8E501FBE65C8498C7]'
        ["BB8E48D53CDA80FE"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // SolidTests.OffsetOrientationTests: box 2 Intersection [Offset3D]: the kept walls named modified (decision 2763):
        // line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[46r]M[]' / '5:G[46r]M[19]'; line 3: '6:G[37r]M[]' /
        // '6:G[37r]M[18r]'; line 5: '8:G[36r]M[]' / '8:G[36r]M[22]'; line 6: '9:G[38r]M[]' / '9:G[38r]M[23r]'; line 7:
        // '10:G[48]M[]' / '10:G[48]M[24r]'; line 10: '13:G[51r]M[]' / '13:G[51r]M[3]'; line 11: '15:G[53r]M[]' /
        // '15:G[53r]M[5r]'; line 12: '16:G[40]M[]' / '16:G[40]M[6]'; line 14: '18:G[41]M[]' / '18:G[41]M[8r]'; line 15:
        // '19:G[42r]M[]' / '19:G[42r]M[9]'; line 16: '20:G[55]M[]' / '20:G[55]M[10]'; line 19: '23:G[58]M[]' /
        // '23:G[58]M[13r]'; line 21: '26:G[39r]M[]' / '26:G[39r]M[17r]'; line 22: '27:G[61r]M[]' / '27:G[61r]M[27]'; line 24:
        // '30:G[43]M[]' / '30:G[43]M[30]'
        ["56B6C38681A1FD73"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // TopologyReferenceTests: thicken_face [Thicken]: the kept walls named modified (decision 2763): line 1: '1:G[20]M[]'
        // / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' / '4:G[16]M[6r]'; line 4:
        // '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' / '7:G[23]M[9r]'; line 7:
        // '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["467B2554D01A14BB"] = BRepOffsetAPIMakeThickSolidOracleTests.KeptWallsCause,
        // Shape3DTests: Chamfer [Chamfer]: in both results, and called deleted by native alone (decision 74001): sub-shapes 5
        // 6 7 11 12 15 16 17 21 22 25 26 29
        ["B48F4CAA1D4B8F00"] = StillThereCause,
        // Shape3DTests: ChamferAsymLength [Chamfer]: in both results, and called deleted by native alone (decision 74001):
        // sub-shapes 5 6 7 11 12 15 16 17 21 22 25 26 29
        ["02DA1308A152DE91"] = StillThereCause,
        // Shape3DTests: ChamferAsymLength on a face [Chamfer]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 6 8 9 10 11 16 18 19 20 21 26 29 30
        ["DC4D3B7049E288D3"] = StillThereCause,
        // Shape3DTests: ChamferObjectInstanceReturnsTopology [Chamfer]: in both results, and called deleted by native alone
        // (decision 74001): sub-shapes 6 7 8 12 13 16 17 18 22 23 26 27 30
        ["72D5AC1664B3826A"] = StillThereCause,
        // TopologyReferenceTests: chamfer_asymmetric [Chamfer]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 7 11 12 17 21 22 25 29
        ["6EDB414EF5E1C6A6"] = StillThereCause,
        // OperationsGenericTests: PartChamferAsymLengthReference [Chamfer operation]: in both results, and called deleted by
        // native alone (decision 74001): sub-shapes 8 12 13 16 17 18 19 20 21 22 23 26 30
        ["F15CFAC7401E5F06"] = StillThereCause,
        // OperationsGenericTests: PartChamferAsymAngleReference [Chamfer operation]: in both results, and called deleted by
        // native alone (decision 74001): sub-shapes 8 12 13 16 17 18 19 20 21 22 23 26 30
        ["DB1F8C5F4A18FE12"] = StillThereCause,
        // InputsUnchangedTests: chamfer [Chamfer operation]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 8 12 13 18 22 23 26 30
        ["1A16F618EE022D54"] = StillThereCause,
        // SolidTests.SolidDraftTests: successful draft [Draft]: the edges and vertices of a draft named (decision 74002):
        // line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5:
        // '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 16: '20:G[]M[]' / '20:G[]M[20]'; line 17: '21:G[]M[]' / '21:G[]M[21]'; line 18:
        // '22:G[]M[]' / '22:G[]M[22]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["299F7523FC02C880"] = OffsetRecordTruth.DraftCause,
        // OperationsPartTests.Draft: SuccessfulDraft [Draft]: the edges and vertices of a draft named (decision 74002): line
        // 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5: '8:G[]M[]'
        // / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8: '11:G[]M[]' /
        // '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12: '16:G[]M[]' /
        // '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15: '19:G[]M[]' /
        // '19:G[]M[19]'; line 16: '20:G[]M[]' / '20:G[]M[20]'; line 17: '21:G[]M[]' / '21:G[]M[21]'; line 18: '22:G[]M[]' /
        // '22:G[]M[22]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23: '29:G[]M[]' /
        // '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["F9075CBD5B54C86F"] = OffsetRecordTruth.DraftCause,
        // OperationsPartTests.Draft: SuccessfulDraft about XY offset [Draft]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 16: '20:G[]M[]' / '20:G[]M[20]'; line 17: '21:G[]M[]' /
        // '21:G[]M[21]'; line 18: '22:G[]M[]' / '22:G[]M[22]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["07924C812F16CD13"] = OffsetRecordTruth.DraftCause,
        // InputsUnchangedTests: draft [Draft]: the edges and vertices of a draft named (decision 74002): line 2: '5:G[]M[]' /
        // '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]';
        // line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9:
        // '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13:
        // '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 16:
        // '20:G[]M[]' / '20:G[]M[20]'; line 17: '21:G[]M[]' / '21:G[]M[21]'; line 18: '22:G[]M[]' / '22:G[]M[22]'; line 20:
        // '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24:
        // '30:G[]M[]' / '30:G[]M[30]'
        ["9F012E7246B153C5"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z 2 taper 10 flipped False [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["8B94B0AE59EB8C2D"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z 2 taper 10 flipped True [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["F7FF5C2428267BBF"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z 2 taper -10 flipped False [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["FCF54DB2507D72ED"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z 2 taper -10 flipped True [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["AADC3A1A247C239B"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z -2 taper 10 flipped False [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["D05057D4BD281EDF"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z -2 taper 10 flipped True [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["2C745B4D312E7B9E"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z -2 taper -10 flipped False [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["84A31E8ACD7D4732"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: rect z -2 taper -10 flipped True [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["D48E65E0788B4958"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: with hole [ExtrudeTaper]: the edges and vertices of a draft named (decision 74002): line
        // 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5: '8:G[]M[]'
        // / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8: '11:G[]M[]' /
        // '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12: '16:G[]M[]' /
        // '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15: '19:G[]M[]' /
        // '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19: '24:G[]M[]' /
        // '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23: '29:G[]M[]' /
        // '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 26: '33:G[]M[]' / '33:G[]M[33]'; line 27: '34:G[]M[]' /
        // '34:G[]M[34]'; line 28: '35:G[]M[]' / '35:G[]M[35]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30: '37:G[]M[]' /
        // '37:G[]M[37]'
        ["F96737FB723128B7"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: with hole flipped [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 26: '33:G[]M[]' / '33:G[]M[33]'; line 27:
        // '34:G[]M[]' / '34:G[]M[34]'; line 28: '35:G[]M[]' / '35:G[]M[35]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30:
        // '37:G[]M[]' / '37:G[]M[37]'
        ["3C6BD17A22E9B870"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: with hole not flipped [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 26: '33:G[]M[]' / '33:G[]M[33]'; line 27:
        // '34:G[]M[]' / '34:G[]M[34]'; line 28: '35:G[]M[]' / '35:G[]M[35]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30:
        // '37:G[]M[]' / '37:G[]M[37]'
        ["94E7A1FB4771F4D8"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: hole through wall (falls back) [ExtrudeTaper]: the edges and vertices of a draft named
        // (decision 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' /
        // '7:G[]M[7]'; line 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' /
        // '10:G[]M[10]'; line 8: '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' /
        // '15:G[]M[15]'; line 12: '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' /
        // '18:G[]M[18]'; line 15: '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' /
        // '23:G[]M[23]'; line 19: '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' /
        // '26:G[]M[26]'; line 23: '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 26: '33:G[]M[]' /
        // '33:G[]M[33]'; line 27: '34:G[]M[]' / '34:G[]M[34]'; line 28: '35:G[]M[]' / '35:G[]M[35]'; line 29: '36:G[]M[]' /
        // '36:G[]M[36]'; line 30: '37:G[]M[]' / '37:G[]M[37]'
        ["3AA379A1A1978061"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: oblique, upright [ExtrudeTaper]: the edges and vertices of a draft named (decision 74002):
        // line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5:
        // '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 26: '33:G[]M[]' / '33:G[]M[33]'; line 27:
        // '34:G[]M[]' / '34:G[]M[34]'; line 28: '35:G[]M[]' / '35:G[]M[35]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30:
        // '37:G[]M[]' / '37:G[]M[37]'
        ["988FA4EA1F3CA5B4"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: oblique [ExtrudeTaper]: the edges and vertices of a draft named (decision 74002): line 2:
        // '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5: '8:G[]M[]' /
        // '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8: '11:G[]M[]' /
        // '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12: '16:G[]M[]' /
        // '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15: '19:G[]M[]' /
        // '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19: '24:G[]M[]' /
        // '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23: '29:G[]M[]' /
        // '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 26: '33:G[]M[]' / '33:G[]M[33]'; line 27: '34:G[]M[]' /
        // '34:G[]M[34]'; line 28: '35:G[]M[]' / '35:G[]M[35]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30: '37:G[]M[]' /
        // '37:G[]M[37]'
        ["C5EAC24910A92687"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: follows direction 0 [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["34E7E8AD42D457E7"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: follows direction 1 [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["CA0A26E087A4FD4D"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: follows direction 2 [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["83081C9A2B9D6FBB"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: follows direction 3 [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["7BFB3D3C0942A735"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: keeps planar sides [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["34A5EB9DBBDE1347"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: star [ExtrudeTaper]: the edges and vertices of a draft named (decision 74002): line 2:
        // '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5: '8:G[]M[]' /
        // '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8: '11:G[]M[]' /
        // '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12: '16:G[]M[]' /
        // '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15: '19:G[]M[]' /
        // '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19: '24:G[]M[]' /
        // '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23: '29:G[]M[]' /
        // '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 25: '31:G[]M[]' / '31:G[]M[31]'; line 26: '32:G[]M[]' /
        // '32:G[]M[32]'; line 27: '33:G[]M[]' / '33:G[]M[33]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30: '37:G[]M[]' /
        // '37:G[]M[37]'; line 31: '38:G[]M[]' / '38:G[]M[38]'; line 32: '39:G[]M[]' / '39:G[]M[39]'; line 33: '40:G[]M[]' /
        // '40:G[]M[40]'; line 35: '43:G[]M[]' / '43:G[]M[43]'; line 36: '44:G[]M[]' / '44:G[]M[44]'; line 37: '45:G[]M[]' /
        // '45:G[]M[45]'; line 38: '46:G[]M[]' / '46:G[]M[46]'; line 39: '47:G[]M[]' / '47:G[]M[47]'; line 41: '50:G[]M[]' /
        // '50:G[]M[50]'; line 42: '51:G[]M[]' / '51:G[]M[51]'; line 43: '52:G[]M[]' / '52:G[]M[52]'; line 44: '53:G[]M[]' /
        // '53:G[]M[53]'; line 45: '54:G[]M[]' / '54:G[]M[54]'; line 47: '57:G[]M[]' / '57:G[]M[57]'; line 48: '58:G[]M[]' /
        // '58:G[]M[58]'; line 49: '59:G[]M[]' / '59:G[]M[59]'; line 50: '60:G[]M[]' / '60:G[]M[60]'; line 51: '61:G[]M[]' /
        // '61:G[]M[61]'; line 53: '64:G[]M[]' / '64:G[]M[64]'; line 54: '65:G[]M[]' / '65:G[]M[65]'; line 55: '66:G[]M[]' /
        // '66:G[]M[66]'; line 56: '67:G[]M[]' / '67:G[]M[67]'; line 57: '68:G[]M[]' / '68:G[]M[68]'; line 59: '71:G[]M[]' /
        // '71:G[]M[71]'; line 60: '72:G[]M[]' / '72:G[]M[72]'; line 61: '73:G[]M[]' / '73:G[]M[73]'; line 62: '74:G[]M[]' /
        // '74:G[]M[74]'; line 63: '75:G[]M[]' / '75:G[]M[75]'; line 65: '78:G[]M[]' / '78:G[]M[78]'; line 66: '79:G[]M[]' /
        // '79:G[]M[79]'; line 67: '80:G[]M[]' / '80:G[]M[80]'; line 68: '81:G[]M[]' / '81:G[]M[81]'; line 69: '82:G[]M[]' /
        // '82:G[]M[82]'; line 71: '85:G[]M[]' / '85:G[]M[85]'; line 72: '86:G[]M[]' / '86:G[]M[86]'; line 73: '87:G[]M[]' /
        // '87:G[]M[87]'; line 74: '88:G[]M[]' / '88:G[]M[88]'; line 75: '89:G[]M[]' / '89:G[]M[89]'; line 77: '92:G[]M[]' /
        // '92:G[]M[92]'; line 78: '93:G[]M[]' / '93:G[]M[93]'; line 79: '94:G[]M[]' / '94:G[]M[94]'; line 80: '95:G[]M[]' /
        // '95:G[]M[95]'; line 81: '96:G[]M[]' / '96:G[]M[96]'; line 83: '99:G[]M[]' / '99:G[]M[99]'; line 84: '100:G[]M[]' /
        // '100:G[]M[100]'; line 85: '101:G[]M[]' / '101:G[]M[101]'; line 86: '102:G[]M[]' / '102:G[]M[102]'; line 87:
        // '103:G[]M[]' / '103:G[]M[103]'; line 89: '106:G[]M[]' / '106:G[]M[106]'; line 90: '107:G[]M[]' / '107:G[]M[107]';
        // line 91: '108:G[]M[]' / '108:G[]M[108]'; line 92: '109:G[]M[]' / '109:G[]M[109]'; line 93: '110:G[]M[]' /
        // '110:G[]M[110]'; line 95: '113:G[]M[]' / '113:G[]M[113]'; line 96: '114:G[]M[]' / '114:G[]M[114]'; line 97:
        // '115:G[]M[]' / '115:G[]M[115]'; line 98: '116:G[]M[]' / '116:G[]M[116]'; line 99: '117:G[]M[]' / '117:G[]M[117]';
        // line 101: '120:G[]M[]' / '120:G[]M[120]'; line 102: '121:G[]M[]' / '121:G[]M[121]'; line 103: '122:G[]M[]' /
        // '122:G[]M[122]'; line 104: '123:G[]M[]' / '123:G[]M[123]'; line 105: '124:G[]M[]' / '124:G[]M[124]'; line 107:
        // '127:G[]M[]' / '127:G[]M[127]'; line 108: '128:G[]M[]' / '128:G[]M[128]'
        ["C24C575F6E6CBBB3"] = OffsetRecordTruth.DraftCause,
        // SolidTests.ExtrudeTaper: collapsing cross 10 [ExtrudeTaper]: the edges and vertices of a draft named (decision
        // 74002): line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line
        // 5: '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'; line 25: '31:G[]M[]' / '31:G[]M[31]'; line 26:
        // '32:G[]M[]' / '32:G[]M[32]'; line 27: '33:G[]M[]' / '33:G[]M[33]'; line 29: '36:G[]M[]' / '36:G[]M[36]'; line 30:
        // '37:G[]M[]' / '37:G[]M[37]'; line 31: '38:G[]M[]' / '38:G[]M[38]'; line 32: '39:G[]M[]' / '39:G[]M[39]'; line 33:
        // '40:G[]M[]' / '40:G[]M[40]'; line 35: '43:G[]M[]' / '43:G[]M[43]'; line 36: '44:G[]M[]' / '44:G[]M[44]'; line 37:
        // '45:G[]M[]' / '45:G[]M[45]'; line 38: '46:G[]M[]' / '46:G[]M[46]'; line 39: '47:G[]M[]' / '47:G[]M[47]'; line 41:
        // '50:G[]M[]' / '50:G[]M[50]'; line 42: '51:G[]M[]' / '51:G[]M[51]'; line 43: '52:G[]M[]' / '52:G[]M[52]'; line 44:
        // '53:G[]M[]' / '53:G[]M[53]'; line 45: '54:G[]M[]' / '54:G[]M[54]'; line 47: '57:G[]M[]' / '57:G[]M[57]'; line 48:
        // '58:G[]M[]' / '58:G[]M[58]'; line 49: '59:G[]M[]' / '59:G[]M[59]'; line 50: '60:G[]M[]' / '60:G[]M[60]'; line 51:
        // '61:G[]M[]' / '61:G[]M[61]'; line 53: '64:G[]M[]' / '64:G[]M[64]'; line 54: '65:G[]M[]' / '65:G[]M[65]'; line 55:
        // '66:G[]M[]' / '66:G[]M[66]'; line 56: '67:G[]M[]' / '67:G[]M[67]'; line 57: '68:G[]M[]' / '68:G[]M[68]'; line 59:
        // '71:G[]M[]' / '71:G[]M[71]'; line 60: '72:G[]M[]' / '72:G[]M[72]'; line 61: '73:G[]M[]' / '73:G[]M[73]'; line 62:
        // '74:G[]M[]' / '74:G[]M[74]'; line 63: '75:G[]M[]' / '75:G[]M[75]'; line 65: '78:G[]M[]' / '78:G[]M[78]'; line 66:
        // '79:G[]M[]' / '79:G[]M[79]'; line 67: '80:G[]M[]' / '80:G[]M[80]'; line 68: '81:G[]M[]' / '81:G[]M[81]'; line 69:
        // '82:G[]M[]' / '82:G[]M[82]'; line 71: '85:G[]M[]' / '85:G[]M[85]'; line 72: '86:G[]M[]' / '86:G[]M[86]'
        ["4BD4E6D5D252806E"] = OffsetRecordTruth.DraftCause,
        // TopologyReferenceTests: extrude_taper [ExtrudeTaper]: the edges and vertices of a draft named (decision 74002):
        // line 2: '5:G[]M[]' / '5:G[]M[5]'; line 3: '6:G[]M[]' / '6:G[]M[6]'; line 4: '7:G[]M[]' / '7:G[]M[7]'; line 5:
        // '8:G[]M[]' / '8:G[]M[8]'; line 6: '9:G[]M[]' / '9:G[]M[9]'; line 7: '10:G[]M[]' / '10:G[]M[10]'; line 8:
        // '11:G[]M[]' / '11:G[]M[11]'; line 9: '12:G[]M[]' / '12:G[]M[12]'; line 11: '15:G[]M[]' / '15:G[]M[15]'; line 12:
        // '16:G[]M[]' / '16:G[]M[16]'; line 13: '17:G[]M[]' / '17:G[]M[17]'; line 14: '18:G[]M[]' / '18:G[]M[18]'; line 15:
        // '19:G[]M[]' / '19:G[]M[19]'; line 17: '22:G[]M[]' / '22:G[]M[22]'; line 18: '23:G[]M[]' / '23:G[]M[23]'; line 19:
        // '24:G[]M[]' / '24:G[]M[24]'; line 20: '25:G[]M[]' / '25:G[]M[25]'; line 21: '26:G[]M[]' / '26:G[]M[26]'; line 23:
        // '29:G[]M[]' / '29:G[]M[29]'; line 24: '30:G[]M[]' / '30:G[]M[30]'
        ["0B57389FE1EFEABE"] = OffsetRecordTruth.DraftCause,
        // FilletFailuresTests.PlainMessage: cube [Fillet]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 6 7 8 10 11 12 13 16 17 18 19 20 21 22 23 26 27 30 31
        ["27722B8B37303497"] = StillThereCause,
        // Shape3DTests: FilletObjectInstanceReturnsTopology box [Fillet]: in both results, and called deleted by native alone
        // (decision 74001): sub-shapes 6 7 8 12 13 16 17 18 22 23 26 27 30
        ["7A9D1E857DAB1BFD"] = StillThereCause,
        // Shape3DTests: FilletObjectInstanceReturnsTopology cylinder [Fillet]: in both results, and called deleted by native
        // alone (decision 74001): sub-shapes 6 7
        ["424FE14164289059"] = StillThereCause,
        // ShapeTests: MaxFillet's fillet too large [Fillet]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 5 6 7 8 9 10 11 12 15 16 17 18 19 20 21 22 25 29 30
        ["2B2D43D74B842F24"] = StillThereCause,
        // SolidSmokeTests: FilletTheTopEdges [Fillet]: in both results, and called deleted by native alone (decision 74001):
        // sub-shapes 7 11 12 17 21 22 25 29
        ["145A7DB70CD81236"] = StillThereCause,
        // SolidTests.OffsetOrientationTests: OffsetCupCanBeFilleted [Fillet]: in both results, and called deleted by native
        // alone (decision 74001): sub-shapes 5 6 7 8 9 15 16
        ["69FFA6E5475B8166"] = StillThereCause,
        // SolidTests.OffsetOrientationTests: OffsetBoxBothWaysAndKinds 2 Arc [Fillet]: in both results, and called deleted by
        // native alone (decision 74001): sub-shapes 7 11 12 15 16 25 26 29 55 56 57 62 63 67 68 71 72 77 78 82 83 87 88 91 94
        // 95 96 99 100 101 102 103 106 107 108 109 112 113 118 123
        ["46487B1060624F87"] = StillThereCause,
        // SolidTests.OffsetOrientationTests: OffsetBoxBothWaysAndKinds 2 Intersection [Fillet]: in both results, and called
        // deleted by native alone (decision 74001): sub-shapes 7 11 12 15 16 25 26 29 47 49 50 54 56 57 60 63
        ["C3934D89B57E5FAA"] = StillThereCause,
        // SolidTests.OffsetOrientationTests: OffsetBoxBothWaysAndKinds -2 Arc [Fillet]: in both results, and called deleted
        // by native alone (decision 74001): sub-shapes 7 11 12 15 16 25 26 29 47 48 49 54 55 59 60 63
        ["994955FA936A3CBA"] = StillThereCause,
        // SolidTests.OffsetOrientationTests: OffsetBoxBothWaysAndKinds -2 Intersection [Fillet]: in both results, and called
        // deleted by native alone (decision 74001): sub-shapes 7 11 12 15 16 25 26 29 47 49 50 54 56 57 60 63
        ["E5637D66C635461D"] = StillThereCause,
        // TopologyReferenceTests: fillet_top [Fillet]: in both results, and called deleted by native alone (decision 74001):
        // sub-shapes 7 11 12 17 21 22 25 29
        ["6E0739E7D2F89AA8"] = StillThereCause,
        // InputsUnchangedTests: fillet top [Fillet operation]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 6 7 8 9 10 11 12 13 16 17 18 19 20 23 24 25 27 28 31 32 33 36 38 39 49 50 51
        ["2E27FD3AC35A8609"] = StillThereCause,
        // OperationsPartTests: SplitWrappedObject [Fillet operation]: in both results, and called deleted by native alone
        // (decision 74001): sub-shapes 8 12 13 18 22 23 26 30
        ["7D854CC429915A25"] = StillThereCause,
        // SelectorTests: plate with a hole [Fillet operation]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 8 12 13 16 17 27 28 31 32 36 38 39 44
        ["793327799D087C9B"] = StillThereCause,
        // SelectorTests: bigger plate [Fillet operation]: in both results, and called deleted by native alone (decision
        // 74001): sub-shapes 8 12 13 16 17 27 28 31 32 36 38 39 44
        ["1038F31C839EC677"] = StillThereCause,
        // Shape1DTests.EdgesTopoParent: window [Fillet operation]: in both results, and called deleted by native alone
        // (decision 74001): sub-shapes 6 7 8 9 10 11 12 13 16 17 18 19 20 23 24 25 26 27 30 31 35 38 40 45 47 52 54 58
        ["3439C9FD58253564"] = StillThereCause,
        // Shape1DTests.EdgesTopoParent: perimeter [Fillet operation]: in both results, and called deleted by native alone
        // (decision 74001): sub-shapes 6 7 8 9 10 11 12 13 16 17 18 19 20 23 24 25 26 27 30 31 32 33 34 35 36 37 39 40 41 44
        // 45 46 49 50 51 54 57 58 59 71
        ["7A8F41F6C4999D88"] = StillThereCause,
        // ShapeMeshTests: TheOrderIsTheShapes [Fillet operation]: in both results, and called deleted by native alone
        // (decision 74001): sub-shapes 8 12 13 18 22 23 26 30
        ["A4FC892BC9DFB035"] = StillThereCause,
        // Shape3DTests.Hollow: box inward [Hollow]: in size the edges and corners a round offset moved named (decision
        // 74003), kept walls with them: line 2: '5:G[]M[]D' / '5:G[1]M[]'; line 3: '6:G[]M[]D' / '6:G[1]M[]'; line 4:
        // '7:G[]M[]D' / '7:G[1]M[]'; line 5: '8:G[]M[]D' / '8:G[1]M[]'; line 6: '9:G[]M[]D' / '9:G[1]M[]'; line 7:
        // '10:G[]M[]D' / '10:G[1]M[]'; line 8: '11:G[]M[]D' / '11:G[1]M[]'; line 9: '12:G[]M[]D' / '12:G[1]M[]'; line 11:
        // '15:G[]M[]D' / '15:G[1]M[]'; line 12: '16:G[]M[]D' / '16:G[1]M[]'; line 13: '17:G[]M[]D' / '17:G[1]M[]'; line 14:
        // '18:G[]M[]D' / '18:G[1]M[]'; line 15: '19:G[]M[]D' / '19:G[1]M[]'; line 16: '20:G[]M[]D' / '20:G[1]M[]'; line 17:
        // '21:G[]M[]D' / '21:G[1]M[]'; line 18: '22:G[]M[]D' / '22:G[1]M[]'; line 20: '25:G[]M[]D' / '25:G[1]M[]'; line 21:
        // '26:G[]M[]D' / '26:G[1]M[]'; line 23: '29:G[]M[]D' / '29:G[1]M[]'; line 24: '30:G[]M[]D' / '30:G[1]M[]'
        ["151735E9DA2BEA8A"] = OffsetRecordTruth.Cause,
        // TopologyReferenceTests: hollow [Hollow]: the edges and corners a round offset moved named (decision 74003), kept
        // walls with them: line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[]M[]' / '5:G[46r]M[19]'; line 3: '6:G[40]M[]'
        // / '6:G[40]M[18r]'; line 4: '7:G[]M[]' / '7:G[47r]M[]'; line 5: '8:G[41r]M[]' / '8:G[41r]M[22]'; line 6:
        // '9:G[42]M[]' / '9:G[42]M[23r]'; line 7: '10:G[]M[]' / '10:G[50]M[24r]'; line 8: '11:G[]M[]' / '11:G[49r]M[]'; line
        // 9: '12:G[]M[]' / '12:G[48r]M[]'; line 10: '13:G[56r]M[]' / '13:G[56r]M[3]'; line 11: '15:G[]M[]' / '15:G[58]M[5r]';
        // line 12: '16:G[37r]M[]' / '16:G[37r]M[6]'; line 13: '17:G[]M[]' / '17:G[59]M[]'; line 14: '18:G[36r]M[]' /
        // '18:G[36r]M[8r]'; line 15: '19:G[38r]M[]' / '19:G[38r]M[9]'; line 16: '20:G[]M[]' / '20:G[53]M[10]'; line 17:
        // '21:G[]M[]' / '21:G[54]M[]'; line 18: '22:G[]M[]' / '22:G[60]M[]'; line 19: '23:G[61]M[]' / '23:G[61]M[13r]'; line
        // 20: '25:G[]M[]' / '25:G[63r]M[]'; line 21: '26:G[39]M[]' / '26:G[39]M[17r]'; line 22: '27:G[51r]M[]' /
        // '27:G[51r]M[27]'; line 23: '29:G[]M[]' / '29:G[55]M[]'; line 24: '30:G[43]M[]' / '30:G[43]M[30]'
        ["C9C7F00F7D1245D2"] = OffsetRecordTruth.Cause,
        // SolidTests.OffsetOrientationTests: box -2 Arc [Offset3D]: the edges and corners a round offset moved named
        // (decision 74003), kept walls with them: line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[]M[]' /
        // '5:G[46r]M[19]'; line 3: '6:G[40]M[]' / '6:G[40]M[18r]'; line 4: '7:G[]M[]' / '7:G[47r]M[]'; line 5: '8:G[41r]M[]'
        // / '8:G[41r]M[22]'; line 6: '9:G[42]M[]' / '9:G[42]M[23r]'; line 7: '10:G[]M[]' / '10:G[50]M[24r]'; line 8:
        // '11:G[]M[]' / '11:G[49r]M[]'; line 9: '12:G[]M[]' / '12:G[48r]M[]'; line 10: '13:G[56r]M[]' / '13:G[56r]M[3]'; line
        // 11: '15:G[]M[]' / '15:G[58]M[5r]'; line 12: '16:G[37r]M[]' / '16:G[37r]M[6]'; line 13: '17:G[]M[]' / '17:G[59]M[]';
        // line 14: '18:G[36r]M[]' / '18:G[36r]M[8r]'; line 15: '19:G[38r]M[]' / '19:G[38r]M[9]'; line 16: '20:G[]M[]' /
        // '20:G[53]M[10]'; line 17: '21:G[]M[]' / '21:G[54]M[]'; line 18: '22:G[]M[]' / '22:G[60]M[]'; line 19: '23:G[61]M[]'
        // / '23:G[61]M[13r]'; line 20: '25:G[]M[]' / '25:G[63r]M[]'; line 21: '26:G[39]M[]' / '26:G[39]M[17r]'; line 22:
        // '27:G[51r]M[]' / '27:G[51r]M[27]'; line 23: '29:G[]M[]' / '29:G[55]M[]'; line 24: '30:G[43]M[]' / '30:G[43]M[30]'
        ["D2F2A0D58378DA59"] = OffsetRecordTruth.Cause,
        // OperationsGenericTests.Offset: OffsetABareSolid [Offset3D]: in size the edges and corners a round offset moved
        // named (decision 74003), kept walls with them: line 2: '5:G[]M[]D' / '5:G[1]M[]'; line 3: '6:G[]M[]D' / '6:G[1]M[]';
        // line 4: '7:G[]M[]D' / '7:G[1]M[]'; line 5: '8:G[]M[]D' / '8:G[1]M[]'; line 6: '9:G[]M[]D' / '9:G[1]M[]'; line 7:
        // '10:G[]M[]D' / '10:G[1]M[]'; line 8: '11:G[]M[]D' / '11:G[1]M[]'; line 9: '12:G[]M[]D' / '12:G[1]M[]'; line 11:
        // '15:G[]M[]D' / '15:G[1]M[]'; line 12: '16:G[]M[]D' / '16:G[1]M[]'; line 13: '17:G[]M[]D' / '17:G[1]M[]'; line 14:
        // '18:G[]M[]D' / '18:G[1]M[]'; line 15: '19:G[]M[]D' / '19:G[1]M[]'; line 16: '20:G[]M[]D' / '20:G[1]M[]'; line 17:
        // '21:G[]M[]D' / '21:G[1]M[]'; line 18: '22:G[]M[]D' / '22:G[1]M[]'; line 20: '25:G[]M[]D' / '25:G[1]M[]'; line 21:
        // '26:G[]M[]D' / '26:G[1]M[]'; line 23: '29:G[]M[]D' / '29:G[1]M[]'; line 24: '30:G[]M[]D' / '30:G[1]M[]'
        ["254EAD0BC684AA1D"] = OffsetRecordTruth.Cause,
        // InputsUnchangedTests: shell [Offset3D]: the edges and corners a round offset moved named (decision 74003), kept
        // walls with them: line 1: '3:G[44]M[]' / '3:G[44]M[20r]'; line 2: '5:G[]M[]' / '5:G[46r]M[19]'; line 3: '6:G[40]M[]'
        // / '6:G[40]M[18r]'; line 4: '7:G[]M[]' / '7:G[47r]M[]'; line 5: '8:G[41r]M[]' / '8:G[41r]M[22]'; line 6:
        // '9:G[42]M[]' / '9:G[42]M[23r]'; line 7: '10:G[]M[]' / '10:G[50]M[24r]'; line 8: '11:G[]M[]' / '11:G[49r]M[]'; line
        // 9: '12:G[]M[]' / '12:G[48r]M[]'; line 10: '13:G[56r]M[]' / '13:G[56r]M[3]'; line 11: '15:G[]M[]' / '15:G[58]M[5r]';
        // line 12: '16:G[37r]M[]' / '16:G[37r]M[6]'; line 13: '17:G[]M[]' / '17:G[59]M[]'; line 14: '18:G[36r]M[]' /
        // '18:G[36r]M[8r]'; line 15: '19:G[38r]M[]' / '19:G[38r]M[9]'; line 16: '20:G[]M[]' / '20:G[53]M[10]'; line 17:
        // '21:G[]M[]' / '21:G[54]M[]'; line 18: '22:G[]M[]' / '22:G[60]M[]'; line 19: '23:G[61]M[]' / '23:G[61]M[13r]'; line
        // 20: '25:G[]M[]' / '25:G[63r]M[]'; line 21: '26:G[39]M[]' / '26:G[39]M[17r]'; line 22: '27:G[51r]M[]' /
        // '27:G[51r]M[27]'; line 23: '29:G[]M[]' / '29:G[55]M[]'; line 24: '30:G[43]M[]' / '30:G[43]M[30]'
        ["F8A428DABB382A8B"] = OffsetRecordTruth.Cause,
    };

    private sealed class Tally
    {
        public int Calls, Identical, FreeMasked, CheckedMasked, Canonical, Attributed, SameError, NoResult, NullAfterSuccess, Histories, HistoriesSame,
                   HistoriesCanonical, HistoriesBySize, Geometric, NativeInvalid, HistoriesGeometric, SolidSplit, Snapshot;
        public readonly List<string> Differences = [];
        public readonly List<string> AttributedCases = [];

        // decision 2763's kept walls, each with every line of the histories that differs, checked exactly (decision 2994)
        public readonly List<string> KeptWalls = [];
        public readonly List<string> Failures = [];
    }

    private readonly SortedDictionary<string, Tally> myTallies = new(StringComparer.Ordinal);
    private readonly List<string> myTranscription = [];
    private int myTranscribed;

    private Tally TallyOf(string theLabel)
    {
        if (!myTallies.TryGetValue(theLabel, out Tally? aTally))
        {
            myTallies[theLabel] = aTally = new Tally();
        }
        return aTally;
    }

    [Fact]
    public void Build123d_phase7_operations_as_native()
    {
        // Known items (decision 2994): each runs its whole body in port-only mode, every comparison it makes of the port's
        // value with native's made with its snapshot of the port's own value (Recorded/Snapshots), and is passed over to
        // where the recording's item ends; the items after it are compared as before
        Tape.KnownItem("call 7: SolidTests.OffsetOrientationTests: cup", new Tape.TapePoint(64161, 582296, 816868805, 62480, 0), KnownCauses.StraightMitre);
        Tape.KnownItem("call 71: FaceTests.SplitByPerimeter: sphere across the seam", new Tape.TapePoint(205270, 2532758, 4045857876, 191729, 0), KnownCauses.HonestSameParameter);
        Tape.KnownItem("call 87: Shape.ToSplines (reference primitives): cylinder", new Tape.TapePoint(392614, 4536698, 3173267608, 376207, 0), KnownCauses.ExactForms);
        Tape.KnownItem("call 88: Shape.ToSplines (reference primitives): cone", new Tape.TapePoint(392672, 4545687, 1636270042, 376228, 0), KnownCauses.ExactForms);
        Tape.KnownItem("call 90: Shape.ToSplines (reference primitives): torus", new Tape.TapePoint(392788, 4556385, 2093959165, 376270, 0), KnownCauses.ExactForms);
        Tape.KnownItem("call 91: Shape.ToSplines (reference primitives): torus NURBS degree 5", new Tape.TapePoint(392846, 4561315, 3329600858, 376291, 0), KnownCauses.ExactForms);
        Tape.KnownItem("call 92: Shape.ToSplines (reference primitives): ellipse face", new Tape.TapePoint(392904, 4566664, 2505226604, 376312, 0), KnownCauses.ExactForms);
        var aFailures = new List<string>();
        List<P7Call> aCalls = Build123dPhase7Capture.Recorded(aFailures);
        foreach (string aFailure in aFailures)
        {
            output.WriteLine("scenario failed: " + aFailure);
        }
        Assert.Empty(aFailures);
        int anItem = 0;
        foreach (P7Call aCall in aCalls)
        {
            Tape.Item($"call {anItem++}: {aCall.Test}: {aCall.Name}", () => CompareCall(aCall));
        }
        Report(aCalls.Count);
    }

    private string Text(N.TopoDS_Shape? theShape) => theShape is null || theShape.IsNull() ? "" : myRun.NativeText(theShape);

    private string Text(Shape? theShape) => theShape is not Shape aS || aS.IsDefault ? "" : myRun.PortText(aS);

    // ---------------------------------------------------------------------------------------------------------------
    // One call

    private void CompareCall(P7Call theCall)
    {
        if (theCall.Op is P7Op.Fillet or P7Op.Chamfer or P7Op.MaxFillet)
        {
            CompareBlend(theCall);
            return;
        }
        string aLabel = Build123dPhase7Capture.Label(theCall);
        string aWhat = $"{theCall.Test}: {theCall.Name} [{aLabel}]";
        Tally aTally = TallyOf(aLabel);
        aTally.Calls++;
        string anOperands = Build123dPhase7Capture.OperandsText(theCall.Operands);

        P7Native aN = Build123dPhase7Capture.RunNative(theCall, Build123dPhase7Capture.NativeOperands(anOperands));
        List<Shape> aPOps = Build123dPhase7Capture.PortOperands(anOperands);
        string aPOpsText = string.Concat(aPOps.Select(BRepTextComparison.Write));
        P7Port aP = Build123dPhase7Capture.RunPort(theCall, aPOps);
        if (string.Concat(aPOps.Select(BRepTextComparison.Write)) != aPOpsText)
        {
            aTally.Differences.Add($"{aWhat}: the port changed its frozen operands");
        }
        if (aP.Result is Shape aPR && !aPR.IsDefault && !aPR.TShape()!.IsFrozen)
        {
            aTally.Differences.Add($"{aWhat}: the port's result isn't frozen");
        }

        string aNText = Text(aN.Result), aPText = Text(aP.Result);
        CheckTranscription(theCall, aN, aWhat);
        if (!Outcome(aTally, aWhat, aN.Error, aN.Status, aNText, aP.Error, aP.Status, aPText, theCall.Op == P7Op.DPrism,
                     () => Text(Build123dPhase7Capture.RunNative(theCall, Build123dPhase7Capture.NativeOperands(anOperands), false).Result),
                     out Match aMatch))
        {
            return;
        }
        // in a known item the history is compared (with its snapshot) where the port gave a result: past its divergence
        // native's result is a stand-in, which mustn't decide what is pinned (decision 2994); native is still asked as recorded
        bool isNativeNull = aN.Result is null || aN.Result.IsNull();
        if (Tape.IsPortOnly ? aP.Result is not Shape { IsDefault: false } : isNativeNull)
        {
            aTally.NullAfterSuccess++;
        }
        else
        {
            CompareHistories(aTally, aWhat, aN.History, aNText, aP.History, aPText, aMatch,
                             theCall.Op is P7Op.ThickSolid or P7Op.MakeOffset && aP.Result is Shape { IsDefault: false } aMade
                                 ? (n, p) => OffsetRecordTruth.Named(n, p, aP.History, aPOps, aMade, theCall.Args.Value)
                                 : theCall.Op is P7Op.Draft && aP.Result is Shape { IsDefault: false } aDrafted
                                 ? (n, p) => OffsetRecordTruth.DraftNamed(n, p, aP.History, aPOps, aDrafted) : static (_, _) => null,
                             theCall.Op is P7Op.ThickSolid or P7Op.MakeOffset);
        }
        ComparePost(theCall, aN, aWhat);
    }

    /// <summary>
    /// Compares the exceptions, the statuses and the results' texts; true if both sides gave a result (possibly null) and it
    /// counts as the same, <paramref name="isBytes"/> if byte-identical (Free masked).
    /// </summary>
    private bool Outcome(Tally theTally, string theWhat, string? theNErr, string theNStatus, string theNText, string? thePErr, string thePStatus,
                         string thePText, bool isCoarse, Func<string> theNativeAgain, out Match theMatch)
    {
        theMatch = Match.Bytes;
        // in a known item, the port's error, status and result are compared with its snapshot, and the comparisons after go
        // on as if they were native's (decision 2994)
        if (Tape.PortOnly(theWhat + " result", $"{thePErr ?? "no error"}; {thePStatus}; {(thePText.Length == 0 ? "no result" : Tape.TextOf(thePText))}",
                          $"{theNErr ?? "no error"}; {theNStatus}; {(theNText.Length == 0 ? "no result" : Tape.TextOf(theNText))}",
                          theNErr == thePErr && theNStatus == thePStatus && (theNText.Length == 0) == (thePText.Length == 0)
                          && (thePText.Length == 0 || BRepTextComparison.Compare(theNText, thePText).IsIdenticalMaskingFree)))
        {
            theTally.Snapshot++;
            return thePErr is null;
        }
        if (theNErr is not null || thePErr is not null)
        {
            if (theNErr == thePErr)
            {
                theTally.SameError++;
                theTally.Failures.Add($"{theWhat}: {theNErr}");
            }
            else
            {
                theTally.Differences.Add($"{theWhat}: native {theNErr ?? theNStatus}, port {thePErr ?? thePStatus}");
            }
            return false;
        }
        if (theNStatus != thePStatus)
        {
            theTally.Differences.Add($"{theWhat}: status native {theNStatus}, port {thePStatus}");
            return false;
        }
        if (theNText.Length == 0 || thePText.Length == 0)
        {
            if ((theNText.Length == 0) != (thePText.Length == 0))
            {
                theTally.Differences.Add($"{theWhat}: native result {(theNText.Length == 0 ? "null" : "present")}, port {(thePText.Length == 0 ? "null" : "present")}");
                return false;
            }
            theTally.NoResult++;
            if (!theNStatus.StartsWith("valid=", StringComparison.Ordinal))
            {
                theTally.Failures.Add($"{theWhat}: no result, {theNStatus}");
            }
            return true;
        }
        BRepTextDiff aDiff = BRepTextComparison.Compare(theNText, thePText);
        if (Environment.GetEnvironmentVariable("P7X_DUMP") is string aDump && !aDiff.IsIdenticalMaskingFree)
        {
            Directory.CreateDirectory(aDump);
            string aBase = Path.Combine(aDump, string.Concat(theWhat.Select(ch => char.IsLetterOrDigit(ch) ? ch : '_')));
            File.WriteAllText(aBase + "_native.brep", theNText);
            File.WriteAllText(aBase + "_port.brep", thePText);
        }
        if (aDiff.IsIdentical || aDiff.IsIdenticalMaskingFree)
        {
            if (aDiff.IsIdentical)
            {
                theTally.Identical++;
            }
            else
            {
                theTally.FreeMasked++;
            }
            return true;
        }
        if (ShapeFixFaceOracleTests.MaskFreeAndChecked(theNText) == ShapeFixFaceOracleTests.MaskFreeAndChecked(thePText))
        {
            // native sets the Checked flag of sub-shapes it shares with its input in place (as decision 738 found for
            // BRepTools::Update), which the port's frozen ones keep
            theTally.CheckedMasked++;
            return true;
        }
        theMatch = Match.Canonical;
        // native again, eight times on operands read at other heap addresses (native iterates some maps in address order,
        // decisions 1017 and 1032): its variants
        var aVariants = new List<string> { theNText };
        var aBallast = new List<N.TopoDS_Shape>();
        for (int i = 0; i < 8; i++)
        {
            for (int j = 0; j < 997 * (i % 4 + 1) + 13 * i; j++)
            {
                using var aPnt = new N.gp_Pnt(j, i, 0);
                using var aV = new N.BRepBuilderAPI_MakeVertex(aPnt);
                aBallast.Add(aV.Vertex());
            }
            string anAgain = theNativeAgain();
            if (anAgain.Length > 0 && !aVariants.Contains(anAgain))
            {
                aVariants.Add(anAgain);
            }
        }
        GC.KeepAlive(aBallast);
        bool isNativeVarying = aVariants.Count > 1;
        Shape aNP = BooleanOracleTests.ReadPort(theNText), aPP = BooleanOracleTests.ReadPort(thePText);
        CanonicalComparison aCanon = CanonicalShapeComparer.Compare(aNP, aPP, new CanonicalOptions { CheckValidity = false });
        bool isSame = aCanon.IsIdentical;
        if (!isSame && isNativeVarying)
        {
            // the port's result is one of native's variants
            isSame = aVariants.Skip(1).Any(v => BRepTextComparison.Compare(v, thePText).IsIdenticalMaskingFree
                                                || CanonicalShapeComparer.Compare(BooleanOracleTests.ReadPort(v), aPP,
                                                                                  new CanonicalOptions { CheckValidity = false }).IsIdentical);
        }
        if (!isSame && isCoarse && isNativeVarying)
        {
            // decision 1017: native DPrism's text varies run to run; its coarse record decides
            isSame = BRepFeatOracleTests.Coarse(aNP) == BRepFeatOracleTests.Coarse(aPP);
        }
        if (isSame && isNativeVarying)
        {
            if (!aCanon.IsIdentical)
            {
                // the port's result is another of native's variants than the first, whose history describes that first
                // one: the histories compare by size (OffsetABareSolid's Offset3D, decision 1032, under a gate's load)
                theMatch = Match.Geometric;
            }
            theTally.Canonical++;
            return true;
        }
        if (isNativeVarying && aVariants.Any(v => BRepOffsetAPIMakeThickSolidOracleTests.Geometric(
                                                      BooleanOracleTests.ReadPort(v), aPP,
                                                      CanonicalShapeComparer.Compare(BooleanOracleTests.ReadPort(v), aPP,
                                                                                     new CanonicalOptions { CheckValidity = false })) is null))
        {
            theMatch = Match.Geometric;
            theTally.Attributed++;
            theTally.AttributedCases.Add($"{theWhat}: decision 1032: native varies ({aVariants.Count} variants in nine runs); the port's result has "
                                         + "native's geometry (sub-shape counts, volume, area, centroid, validity)");
            return true;
        }
        string? aCause = s_attributed.FirstOrDefault(a => theWhat.Contains(a.Prefix, StringComparison.Ordinal)).Cause;
        if (isSame && aCause is not null)
        {
            theTally.Attributed++;
            theTally.AttributedCases.Add($"{theWhat}: {aCause}");
            return true;
        }
        theTally.Differences.Add($"{theWhat}: {aDiff}; canonically {aCanon}; native {(isNativeVarying ? "varies" : "repeats itself")}");
        return false;
    }

    // The history with each result index replaced by the canonical key of that sub-shape of the result read back, each list sorted
    private static string Keyed(string theHistory, string theResultText)
    {
        Shape aResult = BooleanOracleTests.ReadPort(theResultText);
        var aMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aResult, aMap);
        CanonicalKeys aKeys = CanonicalKeys.Build(aResult);
        return System.Text.RegularExpressions.Regex.Replace(theHistory, @"([GM]|left |right )\[([^\]]*)\]", m =>
            m.Groups[1].Value + "[" + string.Join(' ', m.Groups[2].Value.Split(' ', StringSplitOptions.RemoveEmptyEntries)
                                                         .Select(s => (I: int.Parse(s.TrimEnd('r'), CultureInfo.InvariantCulture), R: s.EndsWith('r')))
                                                         .Select(t => (t.I > 0 ? aKeys.Key(aMap[t.I - 1]) : "out") + (t.R ? "r" : ""))
                                                         .Order(StringComparer.Ordinal)) + "]");
    }

    /// <summary>How a result matched native's: byte for byte, canonically (or as one of native's variants), or geometrically.</summary>
    private enum Match { Bytes, Canonical, Geometric }

    // The history with each list replaced by its size, for results that agree only geometrically
    private static string Sized(string theHistory) =>
        System.Text.RegularExpressions.Regex.Replace(theHistory, @"([GM]|left |right )\[([^\]]*)\]",
                                                     m => m.Groups[1].Value + "[" + m.Groups[2].Value.Split(' ', StringSplitOptions.RemoveEmptyEntries).Length + "]");

    private static void CompareHistories(Tally theTally, string theWhat, string theNHistory, string theNText, string thePHistory, string thePText,
                                         Match theMatch, Func<string, string, string?> theNamed, bool theHasWalls)
    {
        // in a known item, whether there is a history to compare is the port's answer (decision 2994)
        if (thePHistory.Length == 0 && (Tape.IsPortOnly || theNHistory.Length == 0))
        {
            return;
        }
        theTally.Histories++;
        if (Tape.PortOnly(theWhat + " history", Tape.TextOf(thePHistory), Tape.TextOf(theNHistory), theNHistory == thePHistory))
        {
            return; // a known item's, compared with its snapshot of the port's own (decision 2994)
        }
        if (theMatch == Match.Geometric)
        {
            if (Sized(theNHistory) == Sized(thePHistory))
            {
                theTally.HistoriesBySize++;
            }
            else if (theNamed(Sized(theNHistory).Replace("[0]", "[]", StringComparison.Ordinal), Sized(thePHistory).Replace("[0]", "[]", StringComparison.Ordinal)) is { } aMoved)
            {
                theTally.KeptWalls.Add($"{theWhat}: in size {aMoved}");
            }
            else
            {
                theTally.Differences.Add($"{theWhat}: histories differ in size: {DeterminismHarness.FirstDifference(Sized(theNHistory), Sized(thePHistory))}");
            }
            return;
        }
        if (theMatch == Match.Bytes)
        {
            if (theNHistory == thePHistory)
            {
                theTally.HistoriesSame++;
            }
            else if (theHasWalls && BRepOffsetAPIMakeThickSolidOracleTests.KeptWalls(theNHistory, thePHistory) is { } aNamed)
            {
                theTally.KeptWalls.Add($"{theWhat}: {aNamed}");
            }
            else if (theNamed(theNHistory, thePHistory) is { } aMoved)
            {
                theTally.KeptWalls.Add($"{theWhat}: {aMoved}");
            }
            else
            {
                theTally.Differences.Add($"{theWhat}: histories differ: {DeterminismHarness.FirstDifference(theNHistory, thePHistory)}");
            }
            return;
        }
        string aNKeyed = Keyed(theNHistory, theNText), aPKeyed = Keyed(thePHistory, thePText);
        if (aNKeyed == aPKeyed)
        {
            theTally.HistoriesCanonical++;
        }
        else if (theHasWalls && BRepOffsetAPIMakeThickSolidOracleTests.KeptWalls(aNKeyed, aPKeyed) is { } aNamed)
        {
            theTally.KeptWalls.Add($"{theWhat}: canonically {aNamed}");
        }
        else if (theNamed(aNKeyed, aPKeyed) is { } aMoved)
        {
            theTally.KeptWalls.Add($"{theWhat}: canonically {aMoved}");
        }
        else
        {
            theTally.Differences.Add($"{theWhat}: histories differ canonically: {DeterminismHarness.FirstDifference(aNKeyed, aPKeyed)}");
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // build123d.NET's finishing step, on native's result in both

    private void ComparePost(P7Call theCall, P7Native theN, string theWhat)
    {
        if (theCall.Post != P7Post.None)
        {
            // the finishing step takes native's result in both: past a known item's divergence that is a stand-in (decision 2994)
            Tape.NeedsNative($"build123d.NET's {theCall.Post} of native's result");
        }
        if (theCall.Post == P7Post.None || (theCall.Post == P7Post.SewSides ? theN.Left is null : theN.Result is null || theN.Result.IsNull()))
        {
            return; // nothing to finish: build123d.NET reports the failure
        }
        string aLabel = $"{Build123dPhase7Capture.Label(theCall)}: then {theCall.Post}";
        N.TopoDS_Shape[] aPostOps = theCall.Post switch
        {
            P7Post.HollowSolid => [theN.Result!, theCall.Operands[0]],
            P7Post.SewSides => [NCompound(theN.Left!), NCompound(theN.Right!)],
            _ => [theN.Result!],
        };
        Tally aTally = TallyOf(aLabel);
        aTally.Calls++;
        string aText = Build123dPhase7Capture.OperandsText(aPostOps);
        (string? aNErr, string aNStatus, N.TopoDS_Shape? aNRes) = NativePost(theCall, Build123dPhase7Capture.NativeOperands(aText));
        List<Shape> aPOps = Build123dPhase7Capture.PortOperands(aText);
        string aPOpsText = string.Concat(aPOps.Select(BRepTextComparison.Write));
        (string? aPErr, string aPStatus, Shape? aPRes) = PortPost(theCall, aPOps);
        if (string.Concat(aPOps.Select(BRepTextComparison.Write)) != aPOpsText)
        {
            aTally.Differences.Add($"{theWhat} {theCall.Post}: the port changed its frozen operands");
        }
        Outcome(aTally, theWhat, aNErr, aNStatus, Text(aNRes), aPErr, aPStatus, Text(aPRes), false,
                () => Text(NativePost(theCall, Build123dPhase7Capture.NativeOperands(aText)).Item3), out _);
    }

    private static N.TopoDS_Compound NCompound(IEnumerable<N.TopoDS_Shape> theShapes)
    {
        using var aB = new N.BRep_Builder();
        var aC = new N.TopoDS_Compound();
        aB.MakeCompound(aC);
        foreach (N.TopoDS_Shape aS in theShapes)
        {
            aB.Add(aC, aS);
        }
        return aC;
    }

    private static List<N.TopoDS_Shape> Children(N.TopoDS_Shape theShape)
    {
        var aList = new List<N.TopoDS_Shape>();
        for (var anIt = new N.TopoDS_Iterator(theShape); anIt.More(); anIt.Next())
        {
            aList.Add(anIt.Value());
        }
        GC.KeepAlive(theShape); // native TopoDS_Iterator holds no reference to the shape it iterates (decision 1109)
        return aList;
    }

    private static N.TopoDS_Shape NFirst(N.TopoDS_Shape theShape, N.TopAbs_ShapeEnum theType)
    {
        using var anExp = new N.TopExp_Explorer(theShape, theType);
        return anExp.Current();
    }

    // TopoUtil.Fix: ShapeFix_Shape on a private copy (geometry included), only if BRepCheck finds the shape invalid
    private static N.TopoDS_Shape NFix(N.TopoDS_Shape theShape)
    {
        using (var aCheck = new N.BRepCheck_Analyzer(theShape))
        {
            if (aCheck.IsValid())
            {
                return theShape;
            }
        }
        using var aCopier = new N.BRepBuilderAPI_Copy(theShape, true, false);
        using var aFix = new N.ShapeFix_Shape(aCopier.Shape());
        aFix.Perform();
        return aFix.Shape();
    }

    // ThreeD.ForwardSolid, then the reversal of an inside-out result
    private static N.TopoDS_Shape NForward(N.TopoDS_Shape theShape)
    {
        N.TopoDS_Shape aSolid = theShape;
        if (theShape.ShapeType() == N.TopAbs_ShapeEnum.TopAbs_SOLID)
        {
            var aFlags = new List<N.TopAbs_Orientation> { theShape.Orientation() };
            aFlags.AddRange(Children(theShape).Select(s => s.Orientation()));
            if (!aFlags.All(f => f == N.TopAbs_Orientation.TopAbs_FORWARD))
            {
                using var aB = new N.BRep_Builder();
                var aForward = new N.TopoDS_Solid();
                aB.MakeSolid(aForward);
                foreach (N.TopoDS_Shape aShell in Children(theShape))
                {
                    var aNew = new N.TopoDS_Shell();
                    aB.MakeShell(aNew);
                    foreach (N.TopoDS_Shape aFace in Children(aShell))
                    {
                        aB.Add(aNew, aFace);
                    }
                    aB.Add(aForward, aNew);
                }
                aSolid = aForward;
            }
        }
        using var aProps = new N.GProp_GProps();
        N.BRepGProp.VolumeProperties(aSolid, aProps);
        return aProps.Mass() < 0 ? aSolid.Reversed() : aSolid;
    }

    private static (string?, string, N.TopoDS_Shape?) NativePost(P7Call theCall, List<N.TopoDS_Shape> theOps)
    {
        try
        {
            switch (theCall.Post)
            {
                case P7Post.HollowSolid:
                {
                    N.TopoDS_Shell aShell1 = N.TopoDS.Shell(NFirst(theOps[0], N.TopAbs_ShapeEnum.TopAbs_SHELL));
                    N.TopoDS_Shell aShell2 = N.TopoDS.Shell(NFirst(theOps[1], N.TopAbs_ShapeEnum.TopAbs_SHELL));
                    using var aMaker = theCall.Args.Value > 0 ? new N.BRepBuilderAPI_MakeSolid(aShell1, aShell2) : new N.BRepBuilderAPI_MakeSolid(aShell2, aShell1);
                    return (null, "", NFix(aMaker.Shape()));
                }
                case P7Post.Offset3D:
                    return (null, "", NForward(theOps[0]));
                case P7Post.OffsetOperation:
                    return (null, "", NFix(NForward(theOps[0])));
                case P7Post.Clean:
                {
                    using var aU = new N.ShapeUpgrade_UnifySameDomain(theOps[0], true, true, true);
                    aU.AllowInternalEdges(false);
                    aU.Build();
                    return (null, "", aU.Shape());
                }
                case P7Post.Validity:
                {
                    using var aCheck = new N.BRepCheck_Analyzer(theOps[0]);
                    aCheck.SetParallel(true);
                    return (null, $"valid={aCheck.IsValid()}", null);
                }
                default: // SewSides
                {
                    var aSides = new List<N.TopoDS_Shape>();
                    foreach (N.TopoDS_Shape aSide in theOps)
                    {
                        List<N.TopoDS_Shape> aFaces = Children(aSide);
                        if (aFaces.Count < 2)
                        {
                            aSides.AddRange(aFaces);
                            continue;
                        }
                        using var aSewing = new N.BRepBuilderAPI_Sewing(Build123dTolerance);
                        aFaces.ForEach(aSewing.Add);
                        aSewing.Perform();
                        aSides.Add(aSewing.SewedShape());
                    }
                    return (null, "", NCompound(aSides));
                }
            }
        }
        catch (N.OcctException e)
        {
            return (Build123dPhase7Capture.ErrorOf(e), "", null);
        }
    }

    private static Shape PFirst(in Shape theShape, ShapeKind theType) => new Explorer(theShape, theType).Current();

    private static List<Shape> PChildren(in Shape theShape)
    {
        var aList = new List<Shape>();
        for (var anIt = new Iterator(theShape); anIt.More(); anIt.Next())
        {
            aList.Add(anIt.Value());
        }
        return aList;
    }

    private static Shape PFix(in Shape theShape)
    {
        if (new Analyzer(theShape).IsValid())
        {
            return theShape;
        }
        var aFix = new ShapeFixer(new Copy(theShape, true, false).Shape());
        aFix.Perform();
        return aFix.Shape();
    }

    private static Shape PForward(in Shape theShape)
    {
        Shape aSolid = theShape;
        if (theShape.Type == ShapeKind.Solid)
        {
            var aFlags = new List<Orientation> { theShape.Orientation };
            aFlags.AddRange(PChildren(theShape).Select(s => s.Orientation));
            if (!aFlags.All(f => f == Orientation.Forward))
            {
                var aB = new BrepBuilder();
                var aForward = new Solid();
                aB.MakeSolid(ref aForward);
                foreach (Shape aShell in PChildren(theShape))
                {
                    var aNew = new Shell();
                    aB.MakeShell(ref aNew);
                    foreach (Shape aFace in PChildren(aShell))
                    {
                        aB.Add(aNew, aFace);
                    }
                    aB.Add(aForward, aNew);
                }
                aSolid = aForward;
            }
        }
        var aProps = new Properties();
        MassPropertiesBuilder.VolumeProperties(aSolid, aProps);
        return aProps.Mass() < 0 ? aSolid.Reversed() : aSolid;
    }

    private static (string?, string, Shape?) PortPost(P7Call theCall, List<Shape> theOps)
    {
        try
        {
            switch (theCall.Post)
            {
                case P7Post.HollowSolid:
                {
                    Shell aShell1 = ShapeCasts.Shell(PFirst(theOps[0], ShapeKind.Shell));
                    Shell aShell2 = ShapeCasts.Shell(PFirst(theOps[1], ShapeKind.Shell));
                    var aMaker = theCall.Args.Value > 0 ? new MakeSolid(aShell1, aShell2) : new MakeSolid(aShell2, aShell1);
                    return (null, "", PFix(aMaker.Shape()));
                }
                case P7Post.Offset3D:
                    return (null, "", PForward(theOps[0]));
                case P7Post.OffsetOperation:
                    return (null, "", PFix(PForward(theOps[0])));
                case P7Post.Clean:
                {
                    var aU = new UnifySameDomain(theOps[0], true, true, true);
                    aU.AllowInternalEdges(false);
                    aU.Build();
                    return (null, "", aU.Shape());
                }
                case P7Post.Validity:
                {
                    var aCheck = new Analyzer(theOps[0]);
                    aCheck.SetParallel(true);
                    return (null, $"valid={aCheck.IsValid()}", null);
                }
                default:
                {
                    var aSides = new List<Shape>();
                    foreach (Shape aSide in theOps)
                    {
                        List<Shape> aFaces = PChildren(aSide);
                        if (aFaces.Count < 2)
                        {
                            aSides.AddRange(aFaces);
                            continue;
                        }
                        var aSewing = new Sewing(Build123dTolerance);
                        aFaces.ForEach(f => aSewing.Add(f));
                        aSewing.Perform();
                        aSides.Add(aSewing.SewedShape());
                    }
                    return (null, "", Builder.MakeCompound(aSides));
                }
            }
        }
        catch (Exception e) when ((Refusal.IsFailure(e) || e is NullReferenceException))
        {
            return (Build123dPhase7Capture.ErrorOf(e), "", null);
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // The transcription: native's replay of the call (and its finishing step) gives build123d.NET's own result

    private void CheckTranscription(P7Call theCall, P7Native theN, string theWhat)
    {
        if (theCall.Op is P7Op.Split || theCall.Post is P7Post.Validity)
        {
            return; // SplitByPerimeter picks the inside by edge lengths, ExtrudeTaper may fall back to a loft: their results aren't the call's
        }
        myTranscribed++;
        N.TopoDS_Shape? aReplay = theN.Result;
        if (aReplay is not null && !aReplay.IsNull() && theCall.Post != P7Post.None)
        {
            N.TopoDS_Shape[] aPostOps = theCall.Post == P7Post.HollowSolid ? [aReplay, theCall.Operands[0]] : [aReplay];
            aReplay = NativePost(theCall, Build123dPhase7Capture.NativeOperands(Build123dPhase7Capture.OperandsText(aPostOps))).Item3;
        }
        bool isReplayFailing = theN.Error is not null || aReplay is null || aReplay.IsNull() || theN.Status.Contains("done=False", StringComparison.Ordinal)
                               || theN.Status.StartsWith("add=False", StringComparison.Ordinal);
        if (theCall.Error is not null || theCall.Result is null)
        {
            if (!isReplayFailing && theCall.Op != P7Op.MakeOffset)
            {
                myTranscription.Add($"{theWhat}: build123d.NET threw {theCall.Error}, the replay succeeded");
            }
            return;
        }
        if (isReplayFailing)
        {
            myTranscription.Add($"{theWhat}: build123d.NET succeeded, the replay failed ({theN.Error ?? theN.Status})");
            return;
        }
        string anExpected = Signature(theCall.Result), aReplayed = Signature(aReplay!);
        if (anExpected != aReplayed)
        {
            myTranscription.Add($"{theWhat}: build123d.NET's {anExpected}, the replay's {aReplayed}");
        }
    }

    // The numbers of solids, faces, edges and vertices, the volume and the area (to nine digits)
    private static string Signature(N.TopoDS_Shape theShape)
    {
        var aCounts = new List<int>();
        foreach (N.TopAbs_ShapeEnum aType in new[] { N.TopAbs_ShapeEnum.TopAbs_SOLID, N.TopAbs_ShapeEnum.TopAbs_FACE, N.TopAbs_ShapeEnum.TopAbs_EDGE,
                                                     N.TopAbs_ShapeEnum.TopAbs_VERTEX })
        {
            using var aMap = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(theShape, aType, aMap);
            aCounts.Add(aMap.Extent());
        }
        using var aVolume = new N.GProp_GProps();
        N.BRepGProp.VolumeProperties(theShape, aVolume);
        using var anArea = new N.GProp_GProps();
        N.BRepGProp.SurfaceProperties(theShape, anArea);
        return string.Create(CultureInfo.InvariantCulture, $"{string.Join("/", aCounts)} volume {aVolume.Mass():G9} area {anArea.Mass():G9}");
    }

    // ---------------------------------------------------------------------------------------------------------------

    private void Report(int theCalls)
    {
        output.WriteLine($"build123d.NET's tests: {theCalls} phase 7 calls");
        int aDifferences = 0;
        foreach ((string aLabel, Tally t) in myTallies)
        {
            output.WriteLine($"{aLabel}: {t.Calls} calls: {t.Identical} byte-identical, {t.FreeMasked} Free-masked, {t.CheckedMasked} Free and "
                             + $"Checked masked, {t.Canonical} canonical (native varies), {t.Geometric} geometrically native's (option C), "
                             + $"{t.NativeInvalid} where native's result is invalid, {t.Attributed} attributed, {t.SameError} the same "
                             + $"exception, {t.NoResult} no result on both sides (or a status only) ({t.NullAfterSuccess} null after success), {t.Differences.Count} "
                             + $"different; histories {t.HistoriesSame} identical, {t.HistoriesCanonical} canonically equal, {t.HistoriesBySize} "
                             + $"equal in size (results equal geometrically), "
                             + $"{t.HistoriesGeometric} equal as sets of sub-shape measures, of {t.Histories}; {t.Snapshot} a known item's snapshot");
            if (t.SolidSplit > 0)
            {
                output.WriteLine($"  attributed: in {t.SolidSplit} results the input solid's own history differs (Modified empty, IsDeleted true; native: "
                                 + "the result's solid, false): the reconstruction records no split of the solid (unit 7R3)");
            }
            foreach (string aF in t.Failures)
            {
                output.WriteLine("  failure on both sides: " + aF);
            }
            foreach (string anA in t.AttributedCases)
            {
                output.WriteLine("  attributed: " + anA);
            }
            foreach (string aD in t.Differences)
            {
                output.WriteLine("  DIFFERENT " + aD);
            }
            aDifferences += t.Differences.Count;
        }
        output.WriteLine($"transcription: {myTranscribed} calls checked against build123d.NET's own results, {myTranscription.Count} differ");
        foreach (string aT in myTranscription)
        {
            output.WriteLine("  transcription: " + aT);
        }
        Assert.Equal(0, aDifferences);
        Assert.Empty(myTranscription);
        KnownDifferences.Check(output, [.. myTallies.Values.SelectMany(t => t.KeptWalls)], s_keptWalls);
    }
}
