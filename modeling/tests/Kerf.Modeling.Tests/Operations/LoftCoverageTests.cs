// The controlled loft's coverage (decisions 88001 to 88006): faces with holes, open sections (a surface loft) and points as
// end sections, each measured on what was built; and the lofts without any of them, to the bit as before.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCoverageTests
{
    private static readonly string[] Variants =
    [
        "two circles", "three circles", "twelve circles", "vase, uneven spacing", "triangle, square, pentagon", "circle to square",
        "ellipses swapping aspect", "spline blob", "twisted ellipses", "ring of six circles", "thread of circles",
    ];

    private static readonly LoftInterpolation[] Rules = [LoftInterpolation.Smooth, LoftInterpolation.Straight, LoftInterpolation.NoOvershoot];

    // Each variant under each rule, free and (open, not Straight) square at both ends: its key and its poles' hash
    private static IEnumerable<(string Key, string Hash)> Unaffected()
    {
        foreach (var name in Variants)
        {
            var (sections, closed, _) = LoftRulesTests.Variant(name);
            foreach (var rule in Rules)
                foreach (var square in new[] { false, true })
                {
                    if ((closed && (rule == LoftInterpolation.NoOvershoot || square)) || (square && rule == LoftInterpolation.Straight))
                        continue;
                    var options = new ModelLoftOptions { Interpolation = rule, Closed = closed };
                    if (square)
                        options = options with { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() };
                    var result = ControlledLoft(sections.Select(w => (Shape)w), options);
                    var key = $"{name}|{rule}|{(square ? "square" : "free")}";
                    yield return (key, result.IsSuccess ? ControlledLoftTests.PolesHash(result.Value.Part.Solids().Single()) : $"refused {result.Error!.Code}");
                }
        }
    }

    // The hashes the L1 base (8cb6ac131) built, before holes, open sections and points
    private static readonly Dictionary<string, string> Before = new()
    {
        ["two circles|Smooth|free"] = "0D2A1640A1A9E684",
        ["two circles|Smooth|square"] = "0996CFAB61A971B1",
        ["two circles|Straight|free"] = "0D2A1640A1A9E684",
        ["two circles|NoOvershoot|free"] = "0D2A1640A1A9E684",
        ["two circles|NoOvershoot|square"] = "7BC00680618BF3E8",
        ["three circles|Smooth|free"] = "77018922BB5AFD86",
        ["three circles|Smooth|square"] = "F5E2CF1B074B0AA0",
        ["three circles|Straight|free"] = "67B22936BE024876",
        ["three circles|NoOvershoot|free"] = "C64E1831BC57D7B6",
        ["three circles|NoOvershoot|square"] = "28557EB3FB7DDBCF",
        ["twelve circles|Smooth|free"] = "3A123B3311BCC690",
        ["twelve circles|Smooth|square"] = "BA921FAABB70EE0F",
        ["twelve circles|Straight|free"] = "1BD649154446AB37",
        ["twelve circles|NoOvershoot|free"] = "88E44A2843A5FC8D",
        ["twelve circles|NoOvershoot|square"] = "D3168853802B397F",
        ["vase, uneven spacing|Smooth|free"] = "A6EA36E0E9278EA8",
        ["vase, uneven spacing|Smooth|square"] = "8BF51182311A4A3C",
        ["vase, uneven spacing|Straight|free"] = "C36EB4113DBCC094",
        ["vase, uneven spacing|NoOvershoot|free"] = "E1B95E23C3A48C43",
        ["vase, uneven spacing|NoOvershoot|square"] = "577488A01B135637",
        ["triangle, square, pentagon|Smooth|free"] = "11DAF01A12821A7C",
        ["triangle, square, pentagon|Smooth|square"] = "8EA1C2A862BD5576",
        ["triangle, square, pentagon|Straight|free"] = "04508190FF2DE949",
        ["triangle, square, pentagon|NoOvershoot|free"] = "759377F4E56117A0",
        ["triangle, square, pentagon|NoOvershoot|square"] = "A7D3A27134571E43",
        ["circle to square|Smooth|free"] = "9EA8A711F96129BD",
        ["circle to square|Smooth|square"] = "D3B69DEFB6029CE5",
        ["circle to square|Straight|free"] = "8EE6498CA69A5BEF",
        ["circle to square|NoOvershoot|free"] = "360F6AA3B1AA800F",
        ["circle to square|NoOvershoot|square"] = "E7AB9C6E1219BE97",
        ["ellipses swapping aspect|Smooth|free"] = "505B22B71C7A2D02",
        ["ellipses swapping aspect|Smooth|square"] = "A39F4A994CC5EEF1",
        ["ellipses swapping aspect|Straight|free"] = "2FEBE6FBF0B7A58C",
        ["ellipses swapping aspect|NoOvershoot|free"] = "40734631A25B3DD2",
        ["ellipses swapping aspect|NoOvershoot|square"] = "F0780C7C6B5FDB46",
        ["spline blob|Smooth|free"] = "DD486A3D90C5AF3A",
        ["spline blob|Smooth|square"] = "861D8D20B29A966F",
        ["spline blob|Straight|free"] = "0D42BC2ED91A04AA",
        ["spline blob|NoOvershoot|free"] = "18EFA256F7FD5468",
        ["spline blob|NoOvershoot|square"] = "82DAFE56A087BB26",
        ["twisted ellipses|Smooth|free"] = "E1813F065FB7BEE3",
        ["twisted ellipses|Smooth|square"] = "2736197203726888",
        ["twisted ellipses|Straight|free"] = "EDB5F5771F41051D",
        ["twisted ellipses|NoOvershoot|free"] = "454352AC11F2AE8F",
        ["twisted ellipses|NoOvershoot|square"] = "EFD57BBC113C7BC2",
        ["ring of six circles|Smooth|free"] = "B6E907A4DCFB9805",
        ["ring of six circles|Straight|free"] = "8A8C4410557B42AA",
        ["thread of circles|Smooth|free"] = "6126A9E6C5DAAE25",
        ["thread of circles|Smooth|square"] = "FAFBB4C794CC63EC",
        ["thread of circles|Straight|free"] = "82B71C04AF6BB3B1",
        ["thread of circles|NoOvershoot|free"] = "B74ECC6011E10E38",
        ["thread of circles|NoOvershoot|square"] = "5B21F700375D7801",
    };

    [Fact]
    public void A_loft_without_holes_open_sections_or_points_builds_the_same_poles_as_before()
    {
        var record = Environment.GetEnvironmentVariable("KERF_LOFTCOVER_RECORD");
        var made = Unaffected().ToList();
        if (record is not null)
        {
            File.WriteAllLines(record, made.Select(m => $"        [\"{m.Key}\"] = \"{m.Hash}\","));
            return;
        }
        Assert.Equal(Before.Count, made.Count);
        Assert.All(made, m => Assert.Equal(Before[m.Key], m.Hash));
    }
}
