// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Engine.Exchange.Brep.Binary;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.BrepRead;

/// <summary>
/// BREP data that makes a read do far more than its size (Swarf's FreeCAD reviews 6 to 8 and this lane's own), written as
/// text from a box Kerf writes, and as binary through the engine's own reader and writer. A reference in the table counts
/// from the end of the whole table, as the format has it.
/// </summary>
internal static partial class HostileBrep
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static string Box()
    {
        var stream = new MemoryStream();
        Assert.True(Brep.Write(Primitives.Box(10, 10, 10).Value.Shape, stream, new BrepWriteOptions { WithTriangles = false }).IsSuccess);
        return Encoding.Latin1.GetString(stream.ToArray()).Replace("\r\n", "\n", StringComparison.Ordinal);
    }

    public static byte[] Bytes(string text) => Encoding.Latin1.GetBytes(text);

    /// <summary>An elementary placement of a 3x4 matrix, by rows.</summary>
    public static string M(params double[] m)
        => "1\n" + string.Join("\n", Enumerable.Range(0, 3).Select(r => string.Join(" ", Enumerable.Range(0, 4).Select(c => m[(4 * r) + c].ToString("R", Inv)))));

    public static string Move(double x) => M(1, 0, 0, x, 0, 1, 0, 0, 0, 0, 1, 0);

    /// <summary>A product of placements: "2 i p i p … 0".</summary>
    public static string P(IEnumerable<(int Index, int Power)> items) => "2 " + string.Concat(items.Select(x => $" {x.Index} {x.Power}")) + " 0";

    public static string WithLocations(string text, IReadOnlyList<string> entries)
    {
        int at = text.IndexOf("Locations 0\n", StringComparison.Ordinal);
        Assert.True(at >= 0);
        return text[..at] + $"Locations {entries.Count}\n" + string.Concat(entries.Select(e => e + "\n")) + text[(at + 12)..];
    }

    public static string V1(string text) => text.Replace("CASCADE Topology V3, (c) Open Cascade", "CASCADE Topology V1, (c) Matra-Datavision", StringComparison.Ordinal);

    [GeneratedRegex(@"^([+-]\d+ \d+ )*\*$")]
    private static partial Regex RefsLine();

    [GeneratedRegex(@"([+-])(\d+) (\d+)")]
    private static partial Regex Reference();

    private static (string Head, int Count, List<string> Lines) Table(string text)
    {
        int at = text.IndexOf("TShapes ", StringComparison.Ordinal);
        int eol = text.IndexOf('\n', at);
        return (text[..at], int.Parse(text[(at + 8)..eol], Inv), [.. text[(eol + 1)..].TrimEnd('\n').Split('\n')]);
    }

    /// <summary>The table's shapes count.</summary>
    public static int Count(string text) => Table(text).Count;

    /// <summary>The 1-based index of the first entry of the type ("Ed", "Sh").</summary>
    public static int First(string text, string type)
    {
        int index = 0;
        bool start = true;
        foreach (string line in Table(text).Lines)
        {
            bool isType = line.Length == 2 && char.IsLetter(line[0]) && char.IsLetter(line[1]);
            if (start && isType)
            {
                index++;
                if (line == type)
                {
                    return index;
                }
            }

            start = !isType && (line.TrimEnd().EndsWith('*') || (line.Length == 0 && start));
        }

        throw new InvalidOperationException("no " + type);
    }

    /// <summary>The table with entries appended (each ending "*"), its references renumbered, and the root given.</summary>
    public static string Appended(string text, IReadOnlyList<string> extra, string? root = null)
    {
        var (head, count, lines) = Table(text);
        int k = extra.Count;
        string Shifted(string line) => Reference().Replace(line, x => $"{x.Groups[1].Value}{int.Parse(x.Groups[2].Value, Inv) + k} {x.Groups[3].Value}");
        for (int i = 0; i < lines.Count - 1; i++)
        {
            if (RefsLine().IsMatch(lines[i].Trim()))
            {
                lines[i] = Shifted(lines[i]);
            }
        }

        return head + $"TShapes {count + k}\n" + string.Join('\n', lines.Take(lines.Count - 1)) + "\n" + string.Concat(extra.Select(e => e + "\n")) + "\n"
               + (root ?? Shifted(lines[^1])) + "\n";
    }

    /// <summary>Every sub-shape reference of the table placed by placement <paramref name="location"/>.</summary>
    public static string AllSubsAt(string text, int location)
    {
        var (head, count, lines) = Table(text);
        for (int i = 0; i < lines.Count - 1; i++)
        {
            if (RefsLine().IsMatch(lines[i].Trim()))
            {
                lines[i] = Reference().Replace(lines[i], x => $"{x.Groups[1].Value}{x.Groups[2].Value} {location}");
            }
        }

        return head + $"TShapes {count}\n" + string.Join('\n', lines) + "\n";
    }

    /// <summary>The root reference replaced.</summary>
    public static string Root(string text, string root)
    {
        string t = text.TrimEnd('\n');
        return t[..(t.LastIndexOf('\n') + 1)] + root + "\n";
    }

    /// <summary>Review 6's probe 610: 1,000 moves, a chain of 999, then products of a move to a power and the chain, each 1,000 items kept.</summary>
    public static string Table610(int lines)
    {
        var locations = Enumerable.Range(1, 1000).Select(i => Move(0.001 * i)).ToList();
        locations.Add(P(Enumerable.Range(1, 999).Select(i => (i, 1))));
        locations.AddRange(Enumerable.Range(0, lines).Select(i => P([(1001, 1), (1 + (i % 1000), 1 + (i / 1000))])));
        return WithLocations(Box(), locations);
    }

    /// <summary>Review 7's walk: copies of the box whose every sub-shape is placed by one chain of <paramref name="chain"/> moves.</summary>
    public static string Walk(int copies, int chain)
    {
        var locations = Enumerable.Range(0, copies).Select(i => Move(20.0 * i)).ToList();
        locations.AddRange(Enumerable.Range(1, chain).Select(i => Move(0.001 * i)));
        locations.Add(P(Enumerable.Range(copies + 1, chain).Select(i => (i, 1))));
        string text = AllSubsAt(WithLocations(Box(), locations), copies + chain + 1);
        string compound = "Co\n\n1100000\n" + string.Concat(Enumerable.Range(1, copies).Select(i => $"+2 {i} ")) + "*";
        return Appended(text, [compound], "+1 0");
    }

    /// <summary>
    /// Builder 8's: a wire listing one of the box's edges <paramref name="edgeUses"/> times, in a face listing the wire
    /// <paramref name="wireUses"/> times, which the root doesn't use.
    /// </summary>
    public static string OrphanFace(int edgeUses, int wireUses, bool v1)
    {
        string box = Box();
        int edge = First(box, "Ed");
        int n = Count(box);
        string wire = "Wi\n\n0101100\n" + string.Concat(Enumerable.Repeat($"+{n + 2 - edge + 1} 0 ", edgeUses)) + "*";
        string face = "Fa\n0  1e-07 1 0\n\n0111000\n" + string.Concat(Enumerable.Repeat("+2 0 ", wireUses)) + "*";
        string text = Appended(box, [wire, face]);
        return v1 ? V1(text) : text;
    }

    /// <summary>The same face, used by the root beside the box (in a compound), so a binary writer keeps it.</summary>
    public static string UsedFace(int edgeUses, int wireUses)
    {
        string box = Box();
        int edge = First(box, "Ed");
        int n = Count(box);
        string wire = "Wi\n\n0101100\n" + string.Concat(Enumerable.Repeat($"+{n + 3 - edge + 1} 0 ", edgeUses)) + "*";
        string face = "Fa\n0  1e-07 1 0\n\n0111000\n" + string.Concat(Enumerable.Repeat("+3 0 ", wireUses)) + "*";
        string compound = "Co\n\n1100000\n+4 0 +2 0 *";
        return Appended(box, [wire, face, compound], "+1 0");
    }

    /// <summary>
    /// Builder 8's: the box's first edge given <paramref name="curves"/> more curves, on as many new planes, or on one
    /// plane at as many placements each of 1,000 items that share all but their last (each comparison reads all 1,000).
    /// </summary>
    public static string Curves(int curves, bool longPlacements)
    {
        string text = Box();
        int e = text.IndexOf("1  1 0 0 10\n", StringComparison.Ordinal);
        Assert.True(e >= 0);
        e += 12;
        if (longPlacements)
        {
            var locations = Enumerable.Range(1, 999).Select(i => Move(0.001 * i)).ToList();
            locations.Add(P(Enumerable.Range(1, 999).Select(i => (i, 1))));
            locations.AddRange(Enumerable.Range(1, curves).Select(k => P([(1000, 1), (k, 1)])));
            text = text[..e] + string.Concat(Enumerable.Range(1, curves).Select(k => $"2  1 1 {1000 + k} 0 10\n")) + text[e..];
            return WithLocations(text, locations);
        }

        int s = text.IndexOf("Surfaces 6\n", StringComparison.Ordinal);
        text = text[..s] + $"Surfaces {6 + curves}\n" + text[(s + 11)..];
        int t = text.IndexOf("\nTriangulations", StringComparison.Ordinal) + 1;
        text = text[..t] + string.Concat(Enumerable.Repeat("1 0 0 0 1 0 -0 0 0 1 0 -1 0 \n", curves)) + text[t..];
        e = text.IndexOf("1  1 0 0 10\n", StringComparison.Ordinal) + 12;
        return text[..e] + string.Concat(Enumerable.Range(7, curves).Select(k => $"2  1 {k} 0 0 10\n")) + text[e..];
    }

    /// <summary>
    /// References repeated at each level: a wire listing an edge <paramref name="fan"/> times, a face the wire, a shell the
    /// face and a solid the shell as often: fan⁴ edge uses from a few kilobytes.
    /// </summary>
    public static string Listed(int fan, bool v1 = false)
    {
        string box = Box();
        int edge = First(box, "Ed");
        int n = Count(box);
        string wire = "Wi\n\n0101100\n" + string.Concat(Enumerable.Repeat($"+{n + 4 - edge + 1} 0 ", fan)) + "*";
        string face = "Fa\n0  1e-07 1 0\n\n0111000\n" + string.Concat(Enumerable.Repeat("+4 0 ", fan)) + "*";
        string shell = "Sh\n\n0111000\n" + string.Concat(Enumerable.Repeat("+3 0 ", fan)) + "*";
        string solid = "So\n\n0100000\n" + string.Concat(Enumerable.Repeat("+2 0 ", fan)) + "*";
        string text = Appended(box, [wire, face, shell, solid], "+1 0");
        return v1 ? V1(text) : text;
    }

    /// <summary>
    /// Review 1's <c>walkpow</c>: review 7's walk, a compound listing a box <paramref name="copies"/> times, every sub-shape
    /// placed by one chain of <paramref name="chain"/> items, the chain a single product line of two turns alternating, so
    /// no items merge, each to the power <paramref name="power"/>. Composing an item works out its turn to its power.
    /// </summary>
    public static string WalkPower(int copies, int power, int chain = 700)
    {
        double a = Math.PI / 3, b = Math.PI / 5;
        var locations = new List<string>
        {
            M(Math.Cos(a), -Math.Sin(a), 0, 0, Math.Sin(a), Math.Cos(a), 0, 0, 0, 0, 1, 0),
            M(1, 0, 0, 0, 0, Math.Cos(b), -Math.Sin(b), 0, 0, Math.Sin(b), Math.Cos(b), 0),
            P(Enumerable.Range(0, chain).Select(i => (1 + (i % 2), power))),
        };
        string text = AllSubsAt(WithLocations(Box(), locations), 3);
        string compound = "Co\n\n1100000\n" + string.Concat(Enumerable.Repeat("+2 0 ", copies)) + "*";
        return Appended(text, [compound], "+1 0");
    }

    /// <summary>
    /// Review 2's nested composition: <paramref name="levels"/> compounds nested, the innermost listing the box, the lowest
    /// <paramref name="twos"/> listing the one below twice, the next <paramref name="fan"/> times and the rest once. Every
    /// reference, the box's sub-shapes' too, is placed by one of 64 entries, each a turn to the power
    /// <paramref name="power"/> − j (j from 0 to 63), so each place composes one item whose power is its path's sum: a
    /// datum meeting itself at every level.
    /// </summary>
    public static string Nested(int levels, int twos, int power, int fan = 1)
    {
        double a = 0.7 / Math.Sqrt(14);
        var locations = new List<string> { M(Math.Cos(0.7), -Math.Sin(0.7), 0, 0, Math.Sin(0.7), Math.Cos(0.7), 0, 0, 0, 0, 1, a) };
        locations.AddRange(Enumerable.Range(0, 64).Select(j => P([(1, power - j)])));
        int next = 0;
        int Next() => 2 + (next++ % 64);
        var (head, count, lines) = Table(WithLocations(Box(), locations));
        for (int i = 0; i < lines.Count - 1; i++)
        {
            if (RefsLine().IsMatch(lines[i].Trim()))
            {
                lines[i] = Reference().Replace(lines[i], x => $"{x.Groups[1].Value}{x.Groups[2].Value} {Next()}");
            }
        }

        string text = head + $"TShapes {count}\n" + string.Join('\n', lines) + "\n";
        var compounds = Enumerable.Range(0, levels)
            .Select(i => "Co\n\n1100000\n" + string.Concat(Enumerable.Range(0, i < twos ? 2 : i == twos ? fan : 1).Select(_ => $"+{levels - i + 1} {Next()} ")) + "*")
            .ToList();
        return Appended(text, compounds, "+1 0");
    }

    /// <summary>A turn about (1, 2, 3) by 0.7 radians and a move, each number written to <paramref name="digits"/> significant digits.</summary>
    public static double[] TurnWritten(int digits)
    {
        double x = 1 / Math.Sqrt(14), y = 2 / Math.Sqrt(14), z = 3 / Math.Sqrt(14);
        double c = Math.Cos(0.7), s = Math.Sin(0.7), k = 1 - c;
        double[] m =
        [
            c + (x * x * k), (x * y * k) - (z * s), (x * z * k) + (y * s), 1,
            (y * x * k) + (z * s), c + (y * y * k), (y * z * k) - (x * s), 2,
            (z * x * k) - (y * s), (z * y * k) + (x * s), c + (z * z * k), 3,
        ];
        return [.. m.Select(v => double.Parse(v.ToString("E" + (digits - 1).ToString(Inv), Inv), Inv))];
    }

    /// <summary>A chain of two moves to the power 500, <paramref name="lines"/> times.</summary>
    public static string Powered(int lines)
    {
        var locations = new List<string> { Move(1), M(1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0), P([(1, 1), (2, 1)]) };
        locations.AddRange(Enumerable.Range(0, lines).Select(_ => P([(3, 500)])));
        return WithLocations(Box(), locations);
    }

    /// <summary>The box placed at the root by the matrix (by rows, 3x4).</summary>
    public static string RootPlaced(params double[] m) => Root(WithLocations(Box(), [M(m)]), "+1 1");

    /// <summary>The box's shell placed in its solid by the matrix.</summary>
    public static string ShellPlaced(params double[] m) => ShellPlacedBy([M(m)], 1);

    /// <summary>The box's shell placed in its solid by placement <paramref name="location"/> of the table given.</summary>
    public static string ShellPlacedBy(IReadOnlyList<string> locations, int location)
    {
        string box = WithLocations(Box(), locations);
        var (head, count, lines) = Table(box);
        int shellRef = count - First(box, "Sh") + 1;
        int at = lines.FindIndex(l => l.Trim() == $"+{shellRef} 0 *");
        Assert.True(at >= 0);
        lines[at] = $"+{shellRef} {location} *";
        return head + $"TShapes {count}\n" + string.Join('\n', lines) + "\n";
    }

    /// <summary>
    /// The box with its shell listing its first face <paramref name="names"/> times, ten to a line, in place of its six faces
    /// (Swarf's FreeCAD round 8 and review 8: one entry of the table naming millions of sub-shapes, about 7 bytes each).
    /// </summary>
    public static string Wide(int names)
    {
        string box = Box();
        int at = box.LastIndexOf("\nSh\n", StringComparison.Ordinal);
        int flags = box.IndexOf('\n', box.IndexOf('\n', at + 4) + 1);
        int end = box.IndexOf('*', flags);
        string[] first = box[(flags + 1)..end].Split([' ', '\n'], StringSplitOptions.RemoveEmptyEntries);
        var list = new StringBuilder(names * (first[0].Length + first[1].Length + 2));
        for (int i = 0; i < names; i++)
        {
            list.Append(first[0]).Append(' ').Append(first[1]).Append(i % 10 == 9 ? '\n' : ' ');
        }

        return box[..(flags + 1)] + list + box[end..];
    }

    /// <summary>Compounds of compounds of the box, a hundred wide, <paramref name="levels"/> deep, the root scaled by 2.</summary>
    public static string ScaledCopies(int levels)
    {
        string C(int r) => "Co\n\n1100000\n" + string.Concat(Enumerable.Repeat($"+{r} 0 ", 100)) + "*";
        var compounds = Enumerable.Range(0, levels).Select(i => C(levels + 1 - i)).ToList();
        return WithLocations(Appended(Box(), compounds, "+1 1"), [M(2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0)]);
    }

    /// <summary>The text read by the engine's own reader (no budget: unbounded, as OCCT) and written as binary.</summary>
    public static byte[] Binary(string text, bool version1 = false)
    {
        BrepTools.Read(out Shape shape, new StringReader(text));
        var stream = new MemoryStream();
        BinTools.Write(shape, stream, true, false, version1 ? BinaryFormatVersion.FormatVersion_VERSION_1 : BinaryFormatVersion.FormatVersion_CURRENT);
        return stream.ToArray();
    }

    /// <summary>
    /// The binary box with its (empty) table of placements replaced: review 6's 610 in binary, products of a move to a
    /// power and a chain of 999, each 1,000 items kept.
    /// </summary>
    public static byte[] BinaryTable610(int lines)
    {
        var stream = new MemoryStream();
        Assert.True(Brep.Write(Primitives.Box(10, 10, 10).Value.Shape, stream, new BrepWriteOptions { Binary = true, WithTriangles = false }).IsSuccess);
        byte[] box = stream.ToArray();
        byte[] empty = Encoding.ASCII.GetBytes("Locations 0\n");
        int at = box.AsSpan().IndexOf(empty);
        Assert.True(at >= 0);
        var table = new MemoryStream();
        table.Write(Encoding.ASCII.GetBytes($"Locations {1001 + lines}\n"));
        byte[] number = new byte[8];
        for (int i = 1; i <= 1000; i++)
        {
            table.WriteByte(1);
            foreach (double v in (ReadOnlySpan<double>)[1, 0, 0, 0.001 * i, 0, 1, 0, 0, 0, 0, 1, 0])
            {
                BinaryPrimitives.WriteDoubleLittleEndian(number, v);
                table.Write(number);
            }
        }

        void Int(int v)
        {
            BinaryPrimitives.WriteInt32LittleEndian(number, v);
            table.Write(number, 0, 4);
        }

        table.WriteByte(2);
        for (int i = 1; i <= 999; i++)
        {
            Int(i);
            Int(1);
        }

        Int(0);
        for (int i = 0; i < lines; i++)
        {
            table.WriteByte(2);
            Int(1001);
            Int(1);
            Int(1 + (i % 1000));
            Int(1 + (i / 1000));
            Int(0);
        }

        return [.. box[..at], .. table.ToArray(), .. box[(at + empty.Length)..]];
    }
}
