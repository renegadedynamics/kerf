// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Kernel.PublicApi.Tests.Areas;

/// <summary>The rules of the area map and its list, on a small made-up project (decision 72001).</summary>
public class AreaMapRulesTests
{
    private const string Map = """
        area Low
          folders: Base
          types: Odd        # in High's folder, but Low's
        area Middle
          files: Mid*
        area High
          folders: Top
        area Apart
          may use only: Low
          folders: Alone
        """;

    private static readonly Dictionary<string, string[]> Files = new()
    {
        ["N.Bottom"] = ["Base/Bottom.cs"],
        ["N.Odd"] = ["Top/Odd.cs"],
        ["N.Middle"] = ["Base/Middle.cs", "Top/Middle.More.cs"],
        ["N.Peak"] = ["Top/Peak.cs"],
        ["N.Island"] = ["Alone/Island.cs"],
    };

    private static IReadOnlyList<string> Problems(string links = "", string list = "", string map = Map, Action<Dictionary<string, string[]>>? change = null)
    {
        var files = new Dictionary<string, string[]>(Files);
        change?.Invoke(files);
        return AreaMap.Check("Made.Up",
            files.ToDictionary(f => f.Key, f => new SortedSet<string>(f.Value.Select(p => $"C:/any/src/Made.Up/{p}"))),
            [.. links.Split(',', StringSplitOptions.RemoveEmptyEntries).Select(l => l.Split('>')).Select(l => new AssemblyLinks.Link("N." + l[0], "N." + l[1], "in the body of M"))],
            "map.txt", map, "list.txt", list).Problems;
    }

    [Theory]
    [InlineData("Peak>Middle,Peak>Bottom,Middle>Bottom,Island>Bottom,Middle>Odd")]
    public void A_link_down_is_allowed(string links) => Assert.Empty(Problems(links));

    [Theory]
    [InlineData("Bottom>Middle", "Bottom (Low) uses Middle (Middle), and Low may not use Middle")]
    [InlineData("Odd>Peak", "Odd (Low) uses Peak (High), and Low may not use High")]
    [InlineData("Island>Peak", "Island (Apart) uses Peak (High), and Apart may not use High")]
    [InlineData("Peak>Island", "Peak (High) uses Island (Apart), and High may not use Apart")]
    public void A_link_up_or_out_of_bounds_is_not(string link, string says) =>
        Assert.StartsWith(says, Assert.Single(Problems(link)), StringComparison.Ordinal);

    [Fact]
    public void A_listed_link_is_let_be_while_it_is_there()
    {
        Assert.Empty(Problems("Bottom>Middle", "Bottom -> Middle  # why"));
        Assert.Contains("line 1: 'Bottom -> Middle' is no longer a wrong link. Good: delete this line", Assert.Single(Problems("", "Bottom -> Middle")));
        Assert.Contains("'Bottom -> Gone' names a type that isn't as written: 'Gone'", Assert.Single(Problems("", "Bottom -> Gone")));
        Assert.Contains("listed twice", Assert.Single(Problems("Bottom>Middle", "Bottom -> Middle\nN.Bottom -> N.Middle")));
    }

    [Fact]
    public void Source_no_area_claims_fails()
    {
        Assert.StartsWith("No area claims any/src/Made.Up/New/Thing.cs (it holds Thing)", Assert.Single(Problems(change: f => f["N.Thing"] = ["New/Thing.cs"])), StringComparison.Ordinal);
        Assert.StartsWith("No area claims", Assert.Single(Problems(change: f => f["N.Thing"] = ["Thing.cs"])), StringComparison.Ordinal);
    }

    [Fact]
    public void Source_generated_code_goes_with_the_type_it_is_for()
    {
        // Added to a type of the project; and a type of the generator's own, which has to be placed only if it uses an area
        Assert.Empty(Problems("Peak>Bottom", change: f => f["N.Peak"] = ["Top/Peak.cs", "obj/Release/Gen/Peak.g.cs"]));
        void Made(Dictionary<string, string[]> f) => f["N.Made"] = ["obj/Release/Gen/Made.g.cs"];
        Assert.Empty(Problems("Peak>Made", change: Made));
        string says = Assert.Single(Problems("Made>Peak", change: Made));
        Assert.StartsWith("The type Made is written by a source generator", says, StringComparison.Ordinal);
        Assert.Contains("Add its name to the 'types:' line", says);
        Assert.Empty(Problems("Made>Peak", map: Map.Replace("folders: Top", "folders: Top\n  types: Made"), change: Made));
    }

    [Fact]
    public void A_type_in_two_areas_has_to_be_given_one()
    {
        Assert.Contains("written in files of different areas", Assert.Single(Problems(change: f => f["N.Both"] = ["Base/Both.cs", "Top/Both.More.cs"])));
        Assert.Empty(Problems(map: Map.Replace("types: Odd", "types: Odd Both"), change: f => f["N.Both"] = ["Base/Both.cs", "Top/Both.More.cs"]));
    }

    [Fact]
    public void What_the_map_names_has_to_be_there()
    {
        Assert.Contains("line 10: no type is in the folder 'Alone' any more", Assert.Single(Problems(change: f => f.Remove("N.Island"))));
        Assert.Contains("no type is in the file 'Mid*' any more", Assert.Single(Problems(change: f => f.Remove("N.Middle"))));
        Assert.Contains("the type 'Odd' is no longer in the assembly", Assert.Single(Problems(change: f => f.Remove("N.Odd"))));
    }

    [Fact]
    public void A_file_claimed_by_name_may_move() =>
        Assert.Empty(Problems("Peak>Middle", change: f => f["N.Middle"] = ["Moved/Middle.cs"]));

    [Fact]
    public void Two_types_of_one_name_are_told_apart()
    {
        void Twin(Dictionary<string, string[]> f) => f["Other.Bottom"] = ["Base/Other.cs"];
        Assert.Contains("could be any of N.Bottom, Other.Bottom. Write the full name", string.Join("\n", Problems("Bottom>Middle", "Bottom -> Middle", change: Twin)));
        Assert.Empty(Problems("Bottom>Middle", "N.Bottom -> Middle", change: Twin));
    }

    [Theory]
    [InlineData("area A\narea A", "already above")]
    [InlineData("folders: X", "expected 'area Name'")]
    [InlineData("area A\n  folder: X", "isn't one of")]
    [InlineData("area A\n  may use only: B\narea B", "isn't an area above it")]
    [InlineData("area A\n  folders: X\narea B\n  folders: X", "listed twice, on lines 2 and 4")]
    public void A_map_that_cannot_be_read_says_why(string map, string says) =>
        Assert.Contains(says, Assert.Throws<FormatException>(() => Problems(map: map)).Message);
}
