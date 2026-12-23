namespace Kerf.Modeling.Tests;

/// <summary>
/// Lofts compared with what they were on Windows: to the bit there, and by value everywhere. The platform's sines and
/// tangents differ in their last bits (kernel/docs/ci.md), and OCCT's conversion of a conic's short arc to a B-spline
/// subtracts an angle from its tangent, which magnifies them: the arc is as exact, but its poles lie elsewhere along it. With
/// every sine, cosine, tangent and power correctly rounded, which gives Linux's hashes for these lofts but five, the poles
/// moved by up to 2e-7 mm; with half of the results a unit in the last place off, by up to 3.6e-7 mm, and the sums compared
/// here by up to 9e-7. One pole's coordinate moved by 1e-4 mm is missed 1 time in 400
/// (both its weights, drawn evenly from -1 to 1, under a twentieth), by 1e-5 mm 1 in 4; one pole more or less is always caught
/// (decision 99702).
/// </summary>
internal static class LoftValues
{
    private const double Within = 5e-6;

    /// <summary>The hash is the one recorded, on Windows; off it, the values say.</summary>
    public static void AssertHash(string recorded, string hash) => Assert.True(SameHash(recorded, hash), $"{hash}, recorded {recorded}");

    /// <summary>
    /// Whether the outcomes are alike: the same hash on Windows; off it, both built (their values are compared by
    /// <see cref="AssertValues"/>) or both failed with the same code.
    /// </summary>
    public static bool SameHash(string recorded, string hash) =>
        recorded == hash || (!OperatingSystem.IsWindows() && !recorded.Contains(' ', StringComparison.Ordinal) && !hash.Contains(' ', StringComparison.Ordinal));

    /// <summary>The faces' numbers are those recorded, within a tolerance (<see cref="LoftCatalogue.Sums"/>).</summary>
    public static void AssertValues(string key, IEnumerable<Face> faces)
    {
        var (count, first, second) = LoftCatalogue.Sums(faces);
        if (Environment.GetEnvironmentVariable("KERF_LOFTVALUES_RECORD") is { } record)
        {
            lock (Recorded)
                File.AppendAllText(record, FormattableString.Invariant($"        [\"{key}\"] = ({count}, {first:R}, {second:R}),\n"));
            return;
        }
        var was = Recorded[key];
        Assert.True(count == was.Count && Math.Abs(first - was.First) <= Within && Math.Abs(second - was.Second) <= Within,
                    FormattableString.Invariant($"{key}: {count} numbers, sums {first:R} and {second:R}; recorded {was.Count}, {was.First:R} and {was.Second:R}"));
    }

    // Recorded on Windows at the commit that added this file, whose hashes were as before it. KERF_LOFTVALUES_RECORD=<file>
    // appends them to a file instead of comparing them
    private static readonly Dictionary<string, (int Count, double First, double Second)> Recorded = new()
    {
        ["ellipses turned|free"] = (248, 35.35372048616259, -96.10481707589159),
        ["ellipses turned|square"] = (428, -13.55447547442823, 26.81584775022813),
        ["coverage|two circles|Smooth|free"] = (174, -24.687835706643273, -29.30537007106598),
        ["coverage|two circles|Smooth|square"] = (294, -139.10661379303568, 108.83343981688472),
        ["coverage|two circles|Straight|free"] = (52, 37.224072901962764, -5.895206947603877),
        ["coverage|two circles|NoOvershoot|free"] = (52, 37.224072901962764, -5.895206947603877),
        ["coverage|two circles|NoOvershoot|square"] = (294, -139.10661379303568, 108.83343981688472),
        ["coverage|three circles|Smooth|free"] = (234, 145.50881476953, 1.6621388591838007),
        ["coverage|three circles|Smooth|square"] = (352, -51.37037433819871, 145.0077894125203),
        ["coverage|three circles|Straight|free"] = (78, -21.947520610385144, -46.13326423576338),
        ["coverage|three circles|NoOvershoot|free"] = (562, 78.52482330530964, 51.60988595660004),
        ["coverage|three circles|NoOvershoot|square"] = (562, 54.433746426672684, 79.10377849048646),
        ["coverage|twelve circles|Smooth|free"] = (758, 57.23942804545088, 2.459306941968895),
        ["coverage|twelve circles|Smooth|square"] = (874, -351.9191155580262, 411.26150014138136),
        ["coverage|twelve circles|Straight|free"] = (312, 2.5366009466949095, -163.2309377495489),
        ["coverage|twelve circles|NoOvershoot|free"] = (2974, 1706.9640927313349, 181.56210115207867),
        ["coverage|twelve circles|NoOvershoot|square"] = (2974, 1708.8893098662284, 200.97301683656337),
        ["coverage|vase, uneven spacing|Smooth|free"] = (294, -206.7408712931584, -54.19828682857322),
        ["coverage|vase, uneven spacing|Smooth|square"] = (410, -64.00295565853796, -5.513033451642336),
        ["coverage|vase, uneven spacing|Straight|free"] = (104, -64.5324242263573, -73.26691620213887),
        ["coverage|vase, uneven spacing|NoOvershoot|free"] = (830, 342.8329241298376, 60.215279619985786),
        ["coverage|vase, uneven spacing|NoOvershoot|square"] = (830, 346.3129791398577, 88.32299157199806),
        ["coverage|triangle, square, pentagon|Smooth|free"] = (196, -17.47370274015829, 108.69433868189327),
        ["coverage|triangle, square, pentagon|Smooth|square"] = (291, -200.76122679067697, 87.19924954417431),
        ["coverage|triangle, square, pentagon|Straight|free"] = (266, 34.69046312317418, 109.80395219445259),
        ["coverage|triangle, square, pentagon|NoOvershoot|free"] = (466, -82.068471056366, -34.73035535876391),
        ["coverage|triangle, square, pentagon|NoOvershoot|square"] = (466, -81.5352076288783, -30.854884823564618),
        ["coverage|circle to square|Smooth|free"] = (546, -99.75431154717732, -26.225903147605585),
        ["coverage|circle to square|Smooth|square"] = (841, 11.788036049920818, 89.71256555802374),
        ["coverage|circle to square|Straight|free"] = (766, 119.24683007313895, 28.633093532036867),
        ["coverage|circle to square|NoOvershoot|free"] = (1366, 193.72942110474463, 91.19875308195738),
        ["coverage|circle to square|NoOvershoot|square"] = (1366, 186.1449967340983, 89.5766648282952),
        ["coverage|ellipses swapping aspect|Smooth|free"] = (234, 103.53671541825022, 3.1020478114621075),
        ["coverage|ellipses swapping aspect|Smooth|square"] = (352, -30.424675754084593, 112.7096202201236),
        ["coverage|ellipses swapping aspect|Straight|free"] = (322, -74.70090838811134, -16.56008460942871),
        ["coverage|ellipses swapping aspect|NoOvershoot|free"] = (562, 43.98193853145841, 32.84275038137062),
        ["coverage|ellipses swapping aspect|NoOvershoot|square"] = (562, 54.96032265278768, 37.29100576229857),
        ["coverage|spline blob|Smooth|free"] = (202, 64.35366801753787, 52.610113322399634),
        ["coverage|spline blob|Smooth|square"] = (304, -67.55528423804002, 100.59156118554459),
        ["coverage|spline blob|Straight|free"] = (274, -95.9672710629601, -118.55535106666518),
        ["coverage|spline blob|NoOvershoot|free"] = (482, 34.80978846619199, -108.42454280263311),
        ["coverage|spline blob|NoOvershoot|square"] = (482, 23.480859222265174, -105.80925876549335),
        ["coverage|twisted ellipses|Smooth|free"] = (442, 21.797792647258042, -154.87523562567057),
        ["coverage|twisted ellipses|Smooth|square"] = (678, 55.17930003766092, 9.79053876903893),
        ["coverage|twisted ellipses|Straight|free"] = (618, 36.46431354322053, 70.46932489492539),
        ["coverage|twisted ellipses|NoOvershoot|free"] = (1098, -116.8841128099525, 212.39880522527133),
        ["coverage|twisted ellipses|NoOvershoot|square"] = (1098, -116.25632934117361, 214.00760969264743),
        ["coverage|ring of six circles|Smooth|free"] = (768, 97.57818866149138, 68.06793716768405),
        ["coverage|ring of six circles|Straight|free"] = (888, -255.58691406921423, -372.24953930930263),
        ["coverage|thread of circles|Smooth|free"] = (2276, -240.8228165393444, -347.19055245463414),
        ["coverage|thread of circles|Smooth|square"] = (2798, 785.5336956765136, 397.8980020988337),
        ["coverage|thread of circles|Straight|free"] = (4688, -245.02398831466957, 609.6746131510827),
        ["coverage|thread of circles|NoOvershoot|free"] = (8468, -329.0372954419836, 317.60416100411555),
        ["coverage|thread of circles|NoOvershoot|square"] = (8468, -322.46412538986897, 312.4639824662404),
        ["catalogue|two circles Smooth"] = (174, 8.438366320093998, -16.68624703470873),
        ["catalogue|vase Smooth"] = (294, -203.58949574812814, -1.484750052671873),
        ["catalogue|circle square circle Smooth"] = (546, -102.11089221401393, -36.84077427177662),
        ["catalogue|ellipses turned Smooth"] = (442, -13.829199003931492, -131.53148454462277),
        ["catalogue|squares turned Smooth"] = (162, -81.03566629691974, 75.83303635605009),
        ["catalogue|blob to circle Smooth"] = (392, -114.70367285732684, 17.873894456399995),
        ["catalogue|triangle to square Smooth"] = (122, -27.131903678605095, 70.80648492338106),
        ["catalogue|square to pentagon Smooth"] = (146, 60.904460659330184, 72.91909889141668),
        ["catalogue|hexagon to square Smooth"] = (170, 106.06858971931834, 40.47021735688645),
        ["catalogue|triangle square pentagon Smooth"] = (196, -9.745532650297363, 83.83854945762066),
        ["catalogue|square to circle Smooth"] = (396, -53.9218760987979, -44.24555312745973),
        ["catalogue|rectangle to rectangle Smooth"] = (122, -18.71355202675259, 37.41031807519761),
        ["catalogue|holes Smooth"] = (544, 3.6998843499074363, -62.15718660470165),
        ["catalogue|tip Smooth"] = (221, 88.81007707702767, 40.552527547824766),
        ["catalogue|open arcs Smooth"] = (74, 3.4317035033200067, -45.642482298801376),
        ["catalogue|two circles Straight"] = (52, 45.29607081324521, 5.08617860912642),
        ["catalogue|vase Straight"] = (104, -46.801270993231526, -70.08008866700763),
        ["catalogue|circle square circle Straight"] = (766, 129.8778688031536, 37.450075476002596),
        ["catalogue|ellipses turned Straight"] = (618, 118.56577448087475, 12.82034070726699),
        ["catalogue|squares turned Straight"] = (218, 102.26468457516748, 67.14548273804542),
        ["catalogue|blob to circle Straight"] = (392, -114.70367285732684, 17.873894456399995),
        ["catalogue|triangle to square Straight"] = (122, -27.131903678605095, 70.80648492338106),
        ["catalogue|square to pentagon Straight"] = (146, 60.904460659330184, 72.91909889141668),
        ["catalogue|hexagon to square Straight"] = (170, 106.06858971931834, 40.47021735688645),
        ["catalogue|triangle square pentagon Straight"] = (266, 51.215979035232024, 89.4298624808338),
        ["catalogue|square to circle Straight"] = (396, -53.9218760987979, -44.24555312745973),
        ["catalogue|rectangle to rectangle Straight"] = (78, 5.925695769053927, 3.4875329773164125),
        ["catalogue|holes Straight"] = (422, -51.7081083845062, -108.65399039900879),
        ["catalogue|tip Straight"] = (309, -77.54564497096672, -41.50471036091261),
        ["catalogue|open arcs Straight"] = (13, -4.484752036321081, -3.4745288938876735),
        ["catalogue|two circles NoOvershoot"] = (52, 45.29607081324521, 5.08617860912642),
        ["catalogue|vase NoOvershoot"] = (830, 323.602812955276, 27.38628241926228),
        ["catalogue|circle square circle NoOvershoot"] = (1366, 195.9348367120047, 82.64299492518353),
        ["catalogue|ellipses turned NoOvershoot"] = (1098, -10.57648640918055, 302.5858982832637),
        ["catalogue|squares turned NoOvershoot"] = (378, 24.89666505098588, -50.258203834457746),
        ["catalogue|blob to circle NoOvershoot"] = (392, -114.70367285732684, 17.873894456399995),
        ["catalogue|triangle to square NoOvershoot"] = (122, -27.131903678605095, 70.80648492338106),
        ["catalogue|square to pentagon NoOvershoot"] = (146, 60.904460659330184, 72.91909889141668),
        ["catalogue|hexagon to square NoOvershoot"] = (170, 106.06858971931834, 40.47021735688645),
        ["catalogue|triangle square pentagon NoOvershoot"] = (466, -24.850628629617958, -8.2203079894402),
        ["catalogue|square to circle NoOvershoot"] = (396, -53.9218760987979, -44.24555312745973),
        ["catalogue|rectangle to rectangle NoOvershoot"] = (78, 5.925695769053927, 3.4875329773164125),
        ["catalogue|holes NoOvershoot"] = (422, -51.7081083845062, -108.65399039900879),
        ["catalogue|tip NoOvershoot"] = (549, 27.487689605062954, 109.03941374177958),
        ["catalogue|open arcs NoOvershoot"] = (13, -4.484752036321081, -3.4745288938876735),
        ["catalogue|vase square ends"] = (410, -52.05075887428218, -10.709846245921028),
        ["catalogue|along start"] = (234, 97.38123453531608, 6.652545982794749),
        ["catalogue|nose"] = (281, -99.13918615904628, 17.09475251962794),
        ["catalogue|ring of circles"] = (768, 109.27233374197779, 93.71000317859591),
        ["catalogue|by parameter"] = (174, 7.530885983477407, -24.584153296298698),
        ["catalogue|arc length throughout"] = (4064, -23.766485984262033, 637.1702142771891),
        ["catalogue|connector"] = (122, -32.41427722867447, 51.46559614682681),
        ["catalogue|seams"] = (170, 64.10204379070451, 38.57050264058698),
        ["catalogue|tangent to a cylinder Smooth"] = (294, -205.7614370763562, 58.54146694988259),
        ["catalogue|tangent to a box, square end Smooth"] = (346, -91.28675364231668, 51.19528633765429),
        ["catalogue|tangent to a loft's side Smooth"] = (1486, -140.92781487467303, 69.50083344203878),
        ["catalogue|square ends with holes Smooth"] = (562, -83.77302985481613, 93.8286568138578),
        ["catalogue|tangent with holes Smooth"] = (442, -64.3701527400603, -19.555573741355342),
        ["catalogue|square open arcs Smooth"] = (104, 56.71365607511327, 40.011151067417664),
        ["catalogue|tangent to a cylinder NoOvershoot"] = (562, -189.3263608826218, -23.357430716990997),
        ["catalogue|tangent to a box, square end NoOvershoot"] = (346, -91.28675364231668, 51.19528633765426),
        ["catalogue|tangent to a loft's side NoOvershoot"] = (2398, -361.72877628080886, 176.9932818731899),
        ["catalogue|square ends with holes NoOvershoot"] = (562, -83.77302985481613, 93.8286568138578),
        ["catalogue|tangent with holes NoOvershoot"] = (562, -255.35589174381667, 16.905740583312554),
        ["catalogue|square open arcs NoOvershoot"] = (134, 21.03187009180348, 3.5641129892689385),
    };
}
