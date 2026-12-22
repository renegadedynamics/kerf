// On-stack replacement on arm64 overwrites a Vector3 local's X with a neighbouring struct's 16-byte field store.
// Expected output: every pass "centres' X 1 11 21: right". With default settings on osx-arm64, .NET 10.0.11, every pass
// is WRONG (X read back as garbage: 1E-45 or 0). Right with DOTNET_TC_OnStackReplacement=0, DOTNET_TieredCompilation=0
// or DOTNET_TC_QuickJitForLoops=0.
using System.Numerics;
using System.Runtime.CompilerServices;

public readonly record struct Box(Vector3 Min, Vector3 Max);

public sealed record Region(Vector3 Centre, Box Box);

public static class Program
{
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Vector3 Centre, Box Box) Get(int i) =>
        (new Vector3(10 * i + 1, 2, 3), new Box(new Vector3(-1), new Vector3(-2)));

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Held(int i, Vector3 d) => i >= 0 && d.Z <= 0;

    private static (List<Region> Regions, Vector3 Footprint) Run(float[] points, Vector3 down)
    {
        var d = Vector3.Normalize(down);
        var right = Vector3.UnitX;
        var back = Vector3.Cross(d, right);
        // A long loop first: Tier0 code for Run is replaced here by its OSR (Tier1-OSR) code, which runs the rest.
        Vector3 min = new(float.MaxValue), max = new(float.MinValue);
        for (var i = 0; i + 2 < points.Length; i += 3)
        {
            var p = new Vector3(points[i], points[i + 1], points[i + 2]);
            var turned = new Vector3(Vector3.Dot(p, right), Vector3.Dot(p, back), -Vector3.Dot(p, d));
            min = Vector3.Min(min, turned);
            max = Vector3.Max(max, turned);
        }

        // In the OSR code, centre and box are spilled to their Tier0 frame slots, box just below centre. box.Max (at
        // offset 12 of the 24-byte Box) is stored with a 16-byte store, whose last 4 bytes land on centre.X.
        var regions = new List<Region>();
        for (var f = 0; f < 3; f++)
        {
            var (centre, box) = Get(f);
            if (Held(f, d))
            {
                regions.Add(new Region(centre, box));
            }
        }

        var footprint = (min + max) / 2;
        return (regions, right * footprint.X + back * footprint.Y - d * min.Z);
    }

    public static int Main()
    {
        var points = new float[300_000];
        var wrong = 0;
        for (var pass = 0; pass < 3; pass++)
        {
            var found = Run(points, -Vector3.UnitZ).Regions;
            var xs = string.Join(" ", found.Select(f => f.Centre.X.ToString(System.Globalization.CultureInfo.InvariantCulture)));
            var right = found.Select((f, i) => f.Centre.X == 10 * i + 1).All(x => x);
            wrong += right ? 0 : 1;
            Console.WriteLine($"pass {pass}: centres' X {xs}: {(right ? "right" : "WRONG")}");
        }

        return wrong;
    }
}
