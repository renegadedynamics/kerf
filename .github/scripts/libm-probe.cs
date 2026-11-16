// A hash of the bits System.Math gives for 100,000 fixed arguments per function, to compare between platforms (unit 19B,
// kernel/docs/ci.md): Math's transcendental functions call the platform's C runtime. dotnet run .github/scripts/libm-probe.cs
using System.Security.Cryptography;

var random = new Random(19);
double[] xs = [.. Enumerable.Range(0, 100_000).Select(_ => (random.NextDouble() - 0.5) * 20)];
double[] ys = [.. Enumerable.Range(0, 100_000).Select(_ => (random.NextDouble() - 0.5) * 20)];
var functions = new (string, Func<double, double, double>)[]
{
    ("Sqrt", (x, _) => Math.Sqrt(Math.Abs(x))), ("Sin", (x, _) => Math.Sin(x)), ("Cos", (x, _) => Math.Cos(x)),
    ("Tan", (x, _) => Math.Tan(x)), ("Asin", (x, _) => Math.Asin(x / 10)), ("Acos", (x, _) => Math.Acos(x / 10)),
    ("Atan", (x, _) => Math.Atan(x)), ("Atan2", Math.Atan2), ("Exp", (x, _) => Math.Exp(x)),
    ("Log", (x, _) => Math.Log(Math.Abs(x))), ("Pow", (x, y) => Math.Pow(Math.Abs(x), y / 4)),
    ("Cbrt", (x, _) => Math.Cbrt(x)), ("Sinh", (x, _) => Math.Sinh(x)), ("Log10", (x, _) => Math.Log10(Math.Abs(x))),
};
Console.WriteLine($"{System.Runtime.InteropServices.RuntimeInformation.RuntimeIdentifier}, .NET {Environment.Version}");
foreach (var (name, f) in functions)
{
    var bytes = xs.Zip(ys).SelectMany(p => BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(f(p.First, p.Second)))).ToArray();
    Console.WriteLine($"libm {name,-6} {Convert.ToHexString(SHA256.HashData(bytes))[..16]}  f(1e22, 0.5)={BitConverter.DoubleToInt64Bits(f(1e22, 0.5)):X16}");
}
