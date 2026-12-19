// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Foundation;
using Kerf.Geometry;
using System.Globalization;
using System.IO.Compression;
using System.Text;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Native OCCT's GeomFill_Gordon and GeomFill_NetworkSurface on reproducible random networks, recorded by
/// tools/gordonrec (unit 5L3): the port rebuilds each case's curves from the recorded B-spline data, runs the same
/// algorithm and writes its results in the recorder's format, every double as its bits; the tokens must be equal.
/// </summary>
public class GeomFill_GordonRecordingsTests(ITestOutputHelper output)
{
    private static readonly Lazy<string[]> Lines = new(Load);

    private static string[] Load()
    {
        using Stream aRes = typeof(GeomFill_GordonRecordingsTests).Assembly.GetManifestResourceStream("GeomFill.gordonrec.txt.gz")
                            ?? throw new InvalidOperationException("GeomFill.gordonrec.txt.gz");
        using GZipStream aGz = new(aRes, CompressionMode.Decompress);
        using StreamReader aReader = new(aGz, Encoding.ASCII);
        return aReader.ReadToEnd().Split('\n', StringSplitOptions.RemoveEmptyEntries);
    }

    private static string Hex(double theValue) =>
        BitConverter.DoubleToInt64Bits(theValue).ToString("x16", CultureInfo.InvariantCulture);

    private sealed class Reader(string[] theTokens)
    {
        private int myPos;

        public string Next() => theTokens[myPos++];

        public int Int() => int.Parse(Next(), CultureInfo.InvariantCulture);

        public double Real() => double.Parse(Next(), NumberStyles.Float, CultureInfo.InvariantCulture);

        public void Expect(string theToken) => Assert.Equal(theToken, Next());

        public BSplineCurve3D Curve()
        {
            int aDegree = Int();
            bool isPeriodic = Int() != 0;
            bool isRational = Int() != 0;
            int aNbPoles = Int();
            NCollection_Array1<Point3D> aPoles = new(1, aNbPoles);
            NCollection_Array1<double> aWeights = new(1, aNbPoles);
            for (int i = 1; i <= aNbPoles; ++i)
            {
                aPoles[i] = new Point3D(Real(), Real(), Real());
                aWeights[i] = isRational ? Real() : 1.0;
            }
            int aNbKnots = Int();
            NCollection_Array1<double> aKnots = new(1, aNbKnots);
            NCollection_Array1<int> aMults = new(1, aNbKnots);
            for (int i = 1; i <= aNbKnots; ++i)
            {
                aKnots[i] = Real();
                aMults[i] = Int();
            }
            return isRational ? new BSplineCurve3D(aPoles, aWeights, aKnots, aMults, aDegree, isPeriodic)
                              : new BSplineCurve3D(aPoles, aKnots, aMults, aDegree, isPeriodic);
        }
    }

    private static void PutSurface(List<string> theOut, BSplineSurface theSurface)
    {
        theOut.Add("ud:" + theSurface.UDegree);
        theOut.Add("vd:" + theSurface.VDegree);
        theOut.Add("up:" + (theSurface.IsUPeriodic ? "1" : "0"));
        theOut.Add("vp:" + (theSurface.IsVPeriodic ? "1" : "0"));
        theOut.Add("ur:" + (theSurface.IsURational ? "1" : "0"));
        theOut.Add("vr:" + (theSurface.IsVRational ? "1" : "0"));
        theOut.Add("nu:" + theSurface.UControlPointCount);
        theOut.Add("nv:" + theSurface.VControlPointCount);
        bool isRational = theSurface.IsURational || theSurface.IsVRational;
        ulong aHash = 14695981039346656037ul;
        int aCount = 0;
        for (int i = 1; i <= theSurface.UControlPointCount; ++i)
        {
            for (int j = 1; j <= theSurface.VControlPointCount; ++j)
            {
                Point3D aP = theSurface.Pole(i, j);
                double aW = isRational ? theSurface.Weight(i, j) : 1.0;
                double[] aVals = [aP.X, aP.Y, aP.Z, aW];
                for (int k = 0; k < (isRational ? 4 : 3); ++k)
                {
                    ulong aBits = (ulong)BitConverter.DoubleToInt64Bits(aVals[k]);
                    for (int b = 0; b < 8; ++b)
                    {
                        aHash ^= (aBits >> (8 * b)) & 0xff;
                        aHash *= 1099511628211ul;
                    }
                }
                if (aCount++ < 12)
                {
                    theOut.Add("p:" + Hex(aP.X) + "," + Hex(aP.Y) + "," + Hex(aP.Z));
                    if (isRational)
                    {
                        theOut.Add("w:" + Hex(aW));
                    }
                }
            }
        }
        theOut.Add("ph:" + aHash.ToString("x16", CultureInfo.InvariantCulture));
        for (int i = 1; i <= theSurface.UKnotCount; ++i)
        {
            theOut.Add("uk:" + Hex(theSurface.UKnot(i)) + "," + theSurface.UMultiplicity(i));
        }
        for (int i = 1; i <= theSurface.VKnotCount; ++i)
        {
            theOut.Add("vk:" + Hex(theSurface.VKnot(i)) + "," + theSurface.VMultiplicity(i));
        }
        double aU0 = theSurface.UKnot(1), aU1 = theSurface.UKnot(theSurface.UKnotCount);
        double aV0 = theSurface.VKnot(1), aV1 = theSurface.VKnot(theSurface.VKnotCount);
        for (int i = 0; i <= 4; ++i)
        {
            for (int j = 0; j <= 4; ++j)
            {
                Point3D aP = theSurface.Value(aU0 + (aU1 - aU0) * i / 4.0, aV0 + (aV1 - aV0) * j / 4.0);
                theOut.Add("g:" + Hex(aP.X) + "," + Hex(aP.Y) + "," + Hex(aP.Z));
            }
        }
    }

    /// <summary>Replays one recorded line; returns the port's tokens and the recorded ones.</summary>
    internal static (List<string> Port, string[] Native) Replay(string theLine)
    {
        string[] aHalves = theLine.Split(" ; ");
        Reader aIn = new(aHalves[0].Split(' '));
        string[] aNative = aHalves[1].Split(' ');
        List<string> anOut = [];
        string aKind = aIn.Next();
        aIn.Next(); // name
        if (aKind == "G")
        {
            bool isParallel = aIn.Int() != 0;
            bool isApprox = aIn.Int() != 0;
            double aTol = aIn.Real();
            aIn.Expect("P");
            int n = aIn.Int();
            NCollection_Array1<Curve3D> aProfiles = new(1, n);
            for (int i = 1; i <= n; ++i)
            {
                aProfiles[i] = aIn.Curve();
            }
            aIn.Expect("Q");
            int m = aIn.Int();
            NCollection_Array1<Curve3D> aGuides = new(1, m);
            for (int j = 1; j <= m; ++j)
            {
                aGuides[j] = aIn.Curve();
            }
            try
            {
                Gordon aGordon = new();
                aGordon.SetParallelMode(isParallel);
                if (isApprox)
                {
                    aGordon.SetApproximationMode(Gordon.ApproximationMode.AllowApproximateFallback);
                }
                aGordon.Init(aProfiles, aGuides, aTol);
                aGordon.Perform();
                Gordon.BuildReport aReport = aGordon.Report();
                anOut.Add("st:" + (int)aReport.Status);
                anOut.Add("fs:" + (int)aReport.FailedStage);
                anOut.Add("ap:" + (aReport.IsApproximate ? "1" : "0"));
                anOut.Add("gap:" + Hex(aReport.MaxContactGap));
                anOut.Add("rep:" + Hex(aReport.MaxReparametrizationDeviation));
                anOut.Add("pd:" + Hex(aReport.MaxProfileDeviation));
                anOut.Add("gd:" + Hex(aReport.MaxGuideDeviation));
                anOut.Add("ad:" + Hex(aReport.MaxApproximationDeviation));
                if (aGordon.IsDone)
                {
                    PutSurface(anOut, aGordon.Surface());
                }
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                anOut.Add("exc");
            }
        }
        else
        {
            double aTol = aIn.Real();
            bool isUClosed = aIn.Int() != 0;
            bool isVClosed = aIn.Int() != 0;
            aIn.Expect("P");
            int n = aIn.Int();
            NCollection_Array1<BSplineCurve3D?> aProfiles = new(1, n);
            for (int i = 1; i <= n; ++i)
            {
                aProfiles[i] = aIn.Curve();
            }
            aIn.Expect("Q");
            int m = aIn.Int();
            NCollection_Array1<BSplineCurve3D?> aGuides = new(1, m);
            for (int j = 1; j <= m; ++j)
            {
                aGuides[j] = aIn.Curve();
            }
            aIn.Expect("V");
            NCollection_Array1<double> aV = new(1, aIn.Int());
            for (int i = 1; i <= aV.Length(); ++i)
            {
                aV[i] = aIn.Real();
            }
            aIn.Expect("U");
            NCollection_Array1<double> aU = new(1, aIn.Int());
            for (int j = 1; j <= aU.Length(); ++j)
            {
                aU[j] = aIn.Real();
            }
            aIn.Expect("X");
            NCollection_Array2<Point3D> aGrid = new(1, m, 1, n);
            for (int j = 1; j <= m; ++j)
            {
                for (int i = 1; i <= n; ++i)
                {
                    aGrid[j, i] = new Point3D(aIn.Real(), aIn.Real(), aIn.Real());
                }
            }
            aIn.Expect("W");
            NCollection_Array2<double> aWeights = new(1, m, 1, n);
            for (int j = 1; j <= m; ++j)
            {
                for (int i = 1; i <= n; ++i)
                {
                    aWeights[j, i] = aIn.Real();
                }
            }
            try
            {
                NetworkSurface aNetwork = new();
                aNetwork.Init(aProfiles, aGuides, aV, aU, aGrid, aWeights, aTol, isUClosed, isVClosed);
                aNetwork.Perform();
                anOut.Add("st:" + (int)aNetwork.Status());
                if (aNetwork.IsDone)
                {
                    PutSurface(anOut, aNetwork.Surface());
                }
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                anOut.Add("exc");
            }
        }
        return (anOut, aNative);
    }

    [Fact]
    public void Gordon_and_NetworkSurface_reproduce_native_bit_for_bit()
    {
        string[] aLines = Lines.Value;
        int aCases = 0, anIdentical = 0, aTokens = 0, aDone = 0;
        Dictionary<string, int> aDiffByKey = [];
        List<string> aFailures = [];
        int aMeasureOnly = 0;
        foreach (string aLine in aLines)
        {
            ++aCases;
            (List<string> aPort, string[] aNative) = Replay(aLine);
            aTokens += aNative.Length;
            if (aNative[0] == "st:1")
            {
                ++aDone;
            }
            bool isSame = aPort.Count == aNative.Length;
            SortedSet<string> aKeys = new(StringComparer.Ordinal);
            for (int k = 0; k < Math.Min(aPort.Count, aNative.Length); ++k)
            {
                if (aPort[k] != aNative[k])
                {
                    isSame = false;
                    string aKey = aNative[k].Split(':')[0];
                    aKeys.Add(aKey);
                    aDiffByKey[aKey] = aDiffByKey.GetValueOrDefault(aKey) + 1;
                }
            }
            if (isSame)
            {
                ++anIdentical;
            }
            else if (aPort.Count == aNative.Length && aKeys.All(k => k is "pd" or "gd" or "rep"))
            {
                // Kerf: the Gordon's own deviation figures, measured densely now; the result is native's
                ++aMeasureOnly;
            }
            else
            {
                string aName = aLine.Split(' ')[1];
                aFailures.Add($"{aName}: {(aLine.StartsWith("G ", StringComparison.Ordinal) ? "Gordon" : "network")} {Rationality(aLine)}; "
                              + $"port {string.Join(' ', aPort.Take(3))}, native {string.Join(' ', aNative.Take(3))}; "
                              + $"{aPort.Count} tokens, native {aNative.Length}; differing {string.Join(' ', aKeys)}");
            }
        }
        output.WriteLine($"{aCases} cases ({aDone} done natively), {aTokens} tokens; {anIdentical} identical, "
                         + $"{aMeasureOnly} differing only in the Gordon's measured deviations");
        foreach (KeyValuePair<string, int> aDiff in aDiffByKey.OrderBy(d => d.Key, StringComparer.Ordinal))
        {
            output.WriteLine($"  differing {aDiff.Key}: {aDiff.Value}");
        }
        Assert.True(aCases >= 380);
        KnownDifferences.Check(output, aFailures, Known);
    }

    // Which families of a recorded case are rational: "profiles r, guides p" (r rational, p polynomial, m mixed)
    private static string Rationality(string theLine)
    {
        string[] aTok = theLine.Split(" ; ")[0].Split(' ');
        Reader aIn = new(aTok);
        string aKind = aIn.Next();
        aIn.Next();
        if (aKind == "G")
        {
            aIn.Next();
            aIn.Next();
            aIn.Next();
        }
        else
        {
            aIn.Next();
            aIn.Next();
            aIn.Next();
        }
        string Family()
        {
            aIn.Next();
            int n = aIn.Int();
            int aRational = 0;
            for (int i = 0; i < n; ++i)
            {
                aRational += aIn.Curve().IsRational ? 1 : 0;
            }
            return aRational == 0 ? "p" : aRational == n ? "r" : "m";
        }
        string aProfiles = Family();
        string aGuides = Family();
        return $"profiles {aProfiles}, guides {aGuides}";
    }

    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // Decision 96101 (placeholder): Gordon networks of rational profiles and polynomial guides are built exactly through
        // both families, with a family's weights lifted to agree; decision 96102: the Gordon's measure is dense.
        // rational-0-2x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 71 tokens, native 71; differing g gd nu nv p pd ph ud uk vd vk w
        ["32B027E74F8BD647"] = "mixed network built exactly; native's exact surface missed its guides by 0.111 (its own measure) and said exact: rational-0-2x3",
        // rational-1-5x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 73 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vd vk vr
        ["C584A0E2F2252667"] = "mixed network built exactly; native fell back to a fit 0.024 off: rational-1-5x4",
        // rational-2-2x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 74 tokens, native 74; differing g gd nu nv p pd ph ud uk vd vk w
        ["5C7DC31789712878"] = "mixed network built exactly; native's exact surface missed its guides by 0.0267 (its own measure) and said exact: rational-2-2x5",
        // rational-3-5x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 75 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vd vk vr
        ["C74AB962ADA55540"] = "mixed network built exactly; native fell back to a fit 0.0287 off: rational-3-5x5",
        // rational-4-4x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 71 tokens, native 8; differing fs gd pd st
        ["5CB972A4DADF81AB"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-4-4x3",
        // rational-5-2x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 74 tokens, native 74; differing g gd nu nv p pd ph ud uk vd vk w
        ["E99098C676F2AF55"] = "mixed network built exactly; native's exact surface missed its guides by 0.136 (its own measure) and said exact: rational-5-2x5",
        // rational-6-2x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 64 tokens, native 70; differing g gd nu nv p pd ph ud uk vd vk w
        ["ACFBD4BFF782474A"] = "mixed network built exactly; native's exact surface missed its guides by 0.116 (its own measure) and said exact: rational-6-2x2",
        // rational-7-3x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 71 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["45A9068CCA6B79CB"] = "mixed network built exactly; native fell back to a fit 0.0326 off: rational-7-3x3",
        // rational-8-5x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 73 tokens, native 8; differing fs gd pd st
        ["5689140F1768D9F8"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-8-5x4",
        // rational-9-3x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 72 tokens, native 72; differing g gd nu nv p pd ph ud uk vd vk w
        ["FE496AE005AA0CF4"] = "mixed network built exactly; native's exact surface missed its guides by 0.102 (its own measure) and said exact: rational-9-3x4",
        // rational-10-2x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 64 tokens, native 70; differing g gd nu nv p pd ph ud uk vd vk w
        ["35EE0F696E4D8FC2"] = "mixed network built exactly; native's exact surface missed its guides by 0.103 (its own measure) and said exact: rational-10-2x2",
        // rational-11-4x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 71 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["715436005E1D385E"] = "mixed network built exactly; native fell back to a fit 0.0806 off: rational-11-4x3",
        // rational-12-2x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 74 tokens, native 74; differing g gd nu nv p pd ph ud uk vd vk w
        ["FB3B2E548B88C0C8"] = "mixed network built exactly; native's exact surface missed its guides by 0.158 (its own measure) and said exact: rational-12-2x5",
        // rational-13-4x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 74 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["627CEB851C292C2C"] = "mixed network built exactly; native fell back to a fit 0.0576 off: rational-13-4x5",
        // rational-14-4x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 74 tokens, native 8; differing fs gd pd st
        ["96DC0C9E9C932AF0"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-14-4x5",
        // rational-15-5x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 75 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vd vk vr
        ["9DA95CA9CCEC03CE"] = "mixed network built exactly; native fell back to a fit 0.152 off: rational-15-5x5",
        // rational-17-2x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 71 tokens, native 71; differing g gd nu nv p pd ph ud uk vd vk w
        ["4B837A997B275082"] = "mixed network built exactly; native's exact surface missed its guides by 0.0893 (its own measure) and said exact: rational-17-2x3",
        // rational-18-5x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 72 tokens, native 72; differing g gd nu nv p pd ph ud uk vd vk w
        ["E63EF654DF0B8A98"] = "mixed network built exactly; native's exact surface missed its guides by 0.252 (its own measure) and said exact: rational-18-5x3",
        // rational-19-5x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 73 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vd vk vr
        ["AA2ABFE6AAE49B39"] = "mixed network built exactly; native fell back to a fit 0.0624 off: rational-19-5x4",
        // rational-20-3x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 71 tokens, native 71; differing g gd nu nv p pd ph ud uk vd vk w
        ["3BA6B2D708E031E2"] = "mixed network built exactly; native's exact surface missed its guides by 0.0472 (its own measure) and said exact: rational-20-3x3",
        // rational-21-5x2: Gordon profiles r, guides p; port st:1 fs:0 ap:1, native st:1 fs:0 ap:1; 58 tokens, native 58; differing ad
        ["1222D16D7CFB5455"] = "the same approximate fit, its figure measured densely; native's 0.091: rational-21-5x2",
        // rational-22-5x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 73 tokens, native 8; differing fs gd pd st
        ["ACF9853F565840BB"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-22-5x4",
        // rational-23-5x3: Gordon profiles r, guides p; port st:1 fs:0 ap:1, native st:1 fs:0 ap:1; 58 tokens, native 58; differing ad
        ["7162CCDCB0032A78"] = "the same approximate fit, its figure measured densely; native's 0.0292: rational-23-5x3",
        // rational-24-2x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 72 tokens, native 72; differing g gd nu nv p pd ph ud uk vd vk w
        ["00648005F311AC7C"] = "mixed network built exactly; native's exact surface missed its guides by 0.0672 (its own measure) and said exact: rational-24-2x4",
        // rational-25-4x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 74 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["983C3A0BD7B5DCE5"] = "mixed network built exactly; native fell back to a fit 0.0302 off: rational-25-4x5",
        // rational-26-2x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 72 tokens, native 72; differing g gd nu nv p pd ph ud uk vd vk w
        ["ED836A15EB2AB309"] = "mixed network built exactly; native's exact surface missed its guides by 0.134 (its own measure) and said exact: rational-26-2x4",
        // rational-27-4x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 70 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["14AF8822588745BA"] = "mixed network built exactly; native fell back to a fit 0.0195 off: rational-27-4x2",
        // rational-28-2x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 64 tokens, native 70; differing g gd nu nv p pd ph ud uk vd vk w
        ["C944A3A12B71093C"] = "mixed network built exactly; native's exact surface missed its guides by 0.0421 (its own measure) and said exact: rational-28-2x2",
        // rational-29-3x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 71 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["BCC8710992DA3261"] = "mixed network built exactly; native fell back to a fit 0.0179 off: rational-29-3x3",
        // rational-30-5x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 73 tokens, native 8; differing fs gd pd st
        ["6582C14F23879955"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-30-5x4",
        // rational-31-3x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 71 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["7C9174A849E78EE4"] = "mixed network built exactly; native fell back to a fit 0.0518 off: rational-31-3x3",
        // rational-32-2x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 74 tokens, native 74; differing g gd nu nv p pd ph ud uk vd vk w
        ["AAD404C985034B66"] = "mixed network built exactly; native's exact surface missed its guides by 0.0535 (its own measure) and said exact: rational-32-2x5",
        // rational-33-3x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 70 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["46A988BAEAE1F708"] = "mixed network built exactly; native fell back to a fit 0.0278 off: rational-33-3x2",
        // rational-34-3x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 70 tokens, native 70; differing g gd nu nv p pd ph ud uk vd vk w
        ["53EF6477378D14FC"] = "mixed network built exactly; native's exact surface missed its guides by 0.0884 (its own measure) and said exact: rational-34-3x2",
        // rational-35-4x2: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:1; 70 tokens, native 58; differing ad ap g gd nu p pd ph ud uk ur vk vr
        ["EF8BDF47E8AA77A4"] = "mixed network built exactly; native fell back to a fit 0.0173 off: rational-35-4x2",
        // rational-36-3x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 72 tokens, native 8; differing fs gd pd st
        ["A664294E504F51F6"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-36-3x4",
        // rational-37-5x4: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 73 tokens, native 73; differing g gd nu nv p pd ph ud uk vd vk w
        ["29E2DF2B1A95098C"] = "mixed network built exactly; native's exact surface missed its guides by 0.0795 (its own measure) and said exact: rational-37-5x4",
        // rational-38-4x3: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:17 fs:5 ap:0; 71 tokens, native 8; differing fs gd pd st
        ["67AF0B401E1C3C24"] = "mixed network built exactly; native's exact construction failed (ConstructionFailed): rational-38-4x3",
        // rational-39-3x5: Gordon profiles r, guides p; port st:1 fs:0 ap:0, native st:1 fs:0 ap:0; 74 tokens, native 74; differing g gd nu nv p pd ph ud uk vd vk w
        ["E3032CCA8427DAE0"] = "mixed network built exactly; native's exact surface missed its guides by 0.11 (its own measure) and said exact: rational-39-3x5",
    };

    [Fact]
    public void Parallel_replay_gives_the_serial_tokens()
    {
        // Every recorded Gordon case, run again with the other parallel mode: the port's result must not change.
        string[] aLines = Lines.Value;
        int aChecked = 0;
        foreach (string aLine in aLines.Where(l => l.StartsWith("G ", StringComparison.Ordinal)).Take(120))
        {
            string[] aTok = aLine.Split(' ');
            aTok[2] = aTok[2] == "1" ? "0" : "1";
            (List<string> aFlipped, _) = Replay(string.Join(' ', aTok));
            (List<string> aPort, _) = Replay(aLine);
            Assert.Equal(aPort, aFlipped);
            ++aChecked;
        }
        Assert.True(aChecked > 100);
    }
}
