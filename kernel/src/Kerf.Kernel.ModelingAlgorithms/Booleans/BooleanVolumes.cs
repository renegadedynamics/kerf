// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Globalization;
using System.Runtime.ExceptionServices;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>The Booleans whose result's volume can be checked against their inputs' (<see cref="BooleanVolumes.Check"/>).</summary>
public enum BooleanKind
{
    /// <summary>The result is no larger than the smaller input, and empty only if no points lie well inside both.</summary>
    Intersect,

    /// <summary>The result is no larger than the object, no smaller than the object less the tools, and has removed something
    /// if points lie well inside both.</summary>
    Cut,

    /// <summary>The result is no smaller than the largest input, and no larger than the inputs together.</summary>
    Fuse,
}

/// <summary>
/// Whether a Boolean's result has a volume its inputs allow (decisions 1860 to 1868). A silent wrong Boolean can give a valid
/// shape, which the validity check can't catch; breaking one of these rules proves the result wrong.
/// </summary>
/// <remarks>
/// The rules are for solids. If anything in the inputs or the result isn't a solid, or a compound of them, or an input's
/// volume isn't positive, there's no rule of volume: so faces, shells and half-spaces. Faces or shells against solids are tried at points instead. A compound's solids may
/// overlap, so its sum is only the most it can hold, and its largest solid the least. Before a rule is said to be broken, the
/// inputs must be valid and bounded, as a volume means nothing otherwise, and the margin grows with their tolerances. An empty
/// common, or a cut that removed nothing, breaks no rule of volume, so points well inside both inputs are looked for instead.
/// </remarks>
public static class BooleanVolumes
{
    // As Kerf.Modeling measures: the default integration can be 3.7% off on swept and B-spline faces (decision 1802), which is
    // more than most of what a rule could find, and on #1659 and #1643 it reported a Cut larger than its object where there was none
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // How far past a rule, for the size of the inputs, a result may be (decision 1861). The corpus's worst good result is 6.8e-5
    // of its larger input, with tolerances of 0.6, and otherwise 6.7e-6
    private const double MarginOfSize = 1e-4;

    // A tolerance makes a shell of its width over a shape's surface, about 6 tolerances over the shape's size of its volume;
    // the corpus's worst good result is 0.67 of a fuzzy value on that measure
    private const double MarginOfTolerance = 10;

    // The most a tolerance may widen the margin, for the size of the inputs (decision 2311). The margin grows with the
    // largest tolerance, the result's among them, and a result that is rubbish has tolerances to match: OCCT #344's fuse
    // with a fuzzy value of 1e-3, two solids of 0.45 for inputs of 55,931 and 51,101, has vertices of 7.2, which by that
    // measure excused a volume of 105,000, and it passed. No tolerance explains a fuse of half its larger input
    private const double MostOfSize = 0.5;

    // Volume is a cube, so anything this small for the shape's box is integration's noise (a half-space's, or two shells' that cancel)
    private const double SmallestOfBox = 1e-9;

    // The points tried in each direction, in the overlap of the inputs' boxes: 343 at most, most of them one classification
    private const int OverlapGrid = 7;

    // The points tried in each direction on a face of a result that isn't solid, and how many faces it may have for that: most of a
    // result's faces come from one or two faces of an input, and this keeps the classifications to a few thousand
    private const int FaceGrid = 9;
    private const int FacesLooked = 64;

    // A face larger than this isn't a part, but a plane or the like with no bounds (Precision::Infinite is 2e100)
    private const double UnboundedFace = 1e7;

    // How far inside both inputs a point must be, for their size, to prove they overlap
    private const double OverlapDepth = 1e-3;

    // How far below zero, as a part of the larger input's volume, a solid's measured volume may be from the measure's noise
    // alone; past it the solid is turned inside out (decision 3148)
    private const double NegativeNoise = 1e-9;

    // Above this tolerance in a result, surfaces nearly touched: a hundred times the usual (decision 1924)
    private const double NearlyTouching = 1e-5;

    // More faces than this in a result or an input and decision 1924's points aren't asked: a corpus case took 8 s
    private const int MostFacesAsked = 64;

    // The points tried in each direction, in the inputs' whole box, where a result's tolerance is that large
    private const int PointsGrid = 4;

    // The points tried in each direction through the object's box of a cut by several tools (decision 2944)
    private const int InsideGrid = 4;

    // How far apart, for the sum of the faces' parts, a result's volume about two points may be, past what its inputs' own gaps
    // explain (unit 15AH): fifty times the precision each face's part is integrated to. R = 5000's commons are 8.7e-5 and 1.2e-4;
    // below this the corpus has results between 1.5e-5 and 4.7e-5 whose volumes OCCT's own figures don't tell from right
    private const double OpenFaces = 5e-5;

    // Further than this from the origin, for their box's diagonal, an input's faces aren't asked at points (unit 15AH)
    private const double FarFromOrigin = 1e4;

    // The points tried in each direction on each face of the inputs of a common or a cut (unit 15AH): fewer than the fuse's proof,
    // as both inputs' faces are asked, and a corpus cut of complex faces took 11.6 s more at 9 by 9
    private const int OffBoundaryGrid = 5;

    // The points tried in each direction on a face of an input a result says lies inside the other, where a point of the
    // input's grid is outside the other but too shallowly to tell (decision 2952)
    private const int ContainedGrid = 9;

    // The most faces of such an input asked again so
    private const int ContainedFaces = 8;

    // How far outside the other input, for the inputs' box, a point of an input must be past the inputs' tolerances to show it
    // isn't inside it (decision 2952): a floor for the distance's rounding, far below any tolerance on parts of ordinary size
    private const double ContainedFloor = 1e-9;

    // The points tried in each direction on each face of each input, for where it lies against the result (unit 15AM): 2 by 2
    // catches what 3 by 3 did (#344, bug25983_1 and bcut_complex/F2) at less than half the classifications
    private const int InputFaceGrid = 2;

    /// <summary>
    /// The error if <paramref name="result"/> can't be what <paramref name="kind"/> makes of <paramref name="arguments"/> and
    /// <paramref name="tools"/>: <c>kerf.invalid-result</c>, naming the rule and the figures, or saying that its faces don't close,
    /// though no point shows it wrong, so the solid they bound isn't the one asked for; <c>measurement.accuracy-unconfirmed</c> where a
    /// volume it needs couldn't be confirmed to its precision, as an unknown volume proves nothing right (decision 2460);
    /// <c>measurement.classification-unknown</c> where a point it needs couldn't be classified (decision 2941). Null
    /// if it may be right, or if no rule applies to these shapes.
    /// </summary>
    /// <param name="kind">The operation.</param>
    /// <param name="arguments">Its objects.</param>
    /// <param name="tools">Its tools.</param>
    /// <param name="result">What it made.</param>
    /// <param name="fuzzyTolerance">Its fuzzy value, which widens the margin.</param>
    public static Diagnostic? Check(BooleanKind kind, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyTolerance = 0) =>
        // Any other expected failure on the way (a fit kept past its tolerance where nothing watches) is the verdict too, an
        // error (decision 3008)
        ExpectedFailures.Verdict((kind, arguments, tools, result, fuzzyTolerance),
            static a => Checked(a.kind, a.arguments, a.tools, a.result, a.fuzzyTolerance, remade: false));

    /// <summary>
    /// <see cref="Check(BooleanKind, IReadOnlyList{Shape}, IReadOnlyList{Shape}, Shape, double)"/> of an unchecked result with a
    /// crossing in doubt (decision 84802): whether its faces close isn't asked, as that says nothing of a crossing left out.
    /// </summary>
    internal static Diagnostic? CheckDoubted(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue) =>
        ExpectedFailures.Verdict((rule, arguments, tools, result, fuzzyValue),
            static a => Checked(a.rule, a.arguments, a.tools, a.result, a.fuzzyValue, remade: false, doubted: true));

    /// <summary>
    /// <see cref="Check(BooleanKind, IReadOnlyList{Shape}, IReadOnlyList{Shape}, Shape, double)"/> of a result made again:
    /// judged by its inputs' tolerances alone, not by any tolerance its own making grew (decision
    /// 2822). A retry with a fuzzy value as large as two near-coincident inputs' offset made them one solid, its tolerance grew to
    /// that, and a check that took the result's tolerance for its margin let through a common of the whole first input.
    /// </summary>
    internal static Diagnostic? CheckAgain(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue) =>
        Checked(rule, arguments, tools, result, fuzzyValue, remade: true);

    private static Diagnostic? Checked(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue,
                                       bool remade, bool doubted = false)
    {
        try
        {
            // A result that passes every other proof can still hold a shell that bounds nothing (decision 2944), asked last so
            // what the others say of a result is as it was; and after it, one whose tolerance the Boolean grew to a part of its
            // size, which nothing of can be shown (decision 2821)
            // (asked once: where a distance was unsure they were asked inside, before the second reading, decision 3030)
            return Judged(rule, arguments, tools, result, fuzzyValue, remade, doubted, out bool askedAfter)
                ?? (askedAfter ? null : Afterwards(rule, arguments, tools, result));
        }
        catch (UnconfirmedMeasureException e)
        {
            return e.Diagnostic;
        }
        catch (UndecidedPointException e)
        {
            // A point the check needs that the classifier couldn't decide, at it and at the points beside it tried, proves
            // nothing right: the check can't vouch for the result (decision 2941)
            return e.Diagnostic;
        }
    }

    // The proofs asked after the points': a shell that bounds nothing, and a tolerance grown to a part of the result's size
    private static Diagnostic? Afterwards(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result) =>
        Membrane(rule, arguments, tools, result) ?? (AllSolids(arguments) && AllSolids(tools) && AllSolids([result]) ? Loose(arguments, tools, result) : null);

    // Whether the proofs after the points' were asked already, and passed (decision 3030)
    private static Diagnostic? Judged(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue,
                                      bool remade, bool doubted, out bool askedAfter)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        // Look at what the shapes are before measuring anything: a Boolean of faces costs nothing here
        if (!AllSolids(arguments) || !AllSolids(tools) || !AllSolids([result]) || !HasSolid(arguments) || !HasSolid(tools))
        {
            var reading = new Reading();
            Diagnostic? faces = Read(rule, reading, Faces(rule, arguments, tools, result, fuzzyValue, reading),
                                     () => Afterwards(rule, arguments, tools, result), () => Faces(rule, arguments, tools, result, fuzzyValue, reading));
            askedAfter = reading.AskedAfter;
            return faces;
        }
        var outcome = new Measure();
        outcome.Add(result);
        // Its classifiers are destroyed when it's done, so their extrema's nodes go back to the budget at once (decision 3023);
        // what it built for its faces goes on to the operation's next check only where it was done to the end (decision 3124)
        using var shared = new Shared(arguments, tools, result, remade, BooleanChecks.ForACheck()) { Doubted = doubted };
        Diagnostic? verdict = Read(rule, shared.Reading, Judging(rule, arguments, tools, result, fuzzyValue, outcome, shared),
                                   () => Afterwards(rule, arguments, tools, result),
                                   () => Judging(rule, arguments, tools, result, fuzzyValue, outcome, shared));
        shared.Done();
        askedAfter = shared.Reading.AskedAfter;
        return verdict;
    }

    // Faces or shells against solids, in one reading
    private static Diagnostic? Faces(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue,
                                     Reading reading)
    {
        try
        {
            return FacesAgainstSolids(rule, arguments, tools, result, fuzzyValue, reading);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            // A point that can't be judged proves nothing, and the Boolean itself worked
            return null;
        }
    }

    // Kerf (decision 3030): a distance a check reads is the value its search found, which the truth may be below
    // by the search's uncertainty (its allowance: a thousandth of the value where a pair is proved only so far, and the gap
    // between a face's edges' curves and its own boundary, decision 2949), or further where the search couldn't prove it the
    // least (measurement.distance-unproven, decisions 2736 and 2792). A point is deep only where the least it is proved to be
    // reaches the depth; the check read the found value as exact, so a refusal could rest on a point no deeper than the inputs'
    // tolerances. The first reading takes each distance the way that asks proof of a refusal: a point counts against the result
    // only where it is proved deep, and is excused (held on the result's boundary by its classifier) wherever it may be deep. It
    // refuses only on proved figures. Where it passes and a distance was unsure (its found value and its proved bound either
    // side of the depth), the check is read again the other way, each unsure point counted against the result and excused only
    // where proved deep: a refusal then rests on figures that aren't proved, and says so, still kerf.invalid-result, as the
    // check can't vouch for the result (decision 2941's way). The proofs the check asks after the points' are asked before the
    // second reading, so a result they refuse on proved figures (a tolerance grown to a part of its size) says so, as it did.
    // Where neither reading refuses, no way of reading the unsure figures would, so the pass is as sound as any; and where
    // every figure is sure, the first reading is the only one, the check as it was
    internal static Diagnostic? Read(BooleanKind rule, Reading reading, Diagnostic? first, Func<Diagnostic?> proved, Func<Diagnostic?> again)
    {
        if (first is not null || reading.Unsure == 0)
        {
            return first;
        }
        if (proved() is { } refused)
        {
            return refused;
        }
        reading.AskedAfter = true;
        reading.AtFound = true;
        if (again() is not { } atFound)
        {
            return null;
        }
        string said = atFound.Message;
        string wrong = $"The {Name(rule)}'s result is wrong: ", unshown = $"The {Name(rule)}'s result can't be shown right: ";
        said = said.StartsWith(wrong, StringComparison.Ordinal) ? said[wrong.Length..]
            : said.StartsWith(unshown, StringComparison.Ordinal) ? said[unshown.Length..]
            : char.ToLowerInvariant(said[0]) + said[1..];
        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
            $"The {Name(rule)}'s result can't be shown right: how far its points lie from the shapes' boundaries isn't proved closely enough to tell, and with each such distance read the way that counts most against the result, {said}"));
    }

    // How a check reads a distance whose search found more than it proved (decision 3030): first so that a refusal
    // rests on proved figures alone, then, where that passed and a figure was unsure, at the values found
    internal sealed class Reading
    {
        // The second reading: an unsure distance counts as deep for a point against the result, and as shallow for one excused
        public bool AtFound { get; set; }

        // The proofs after the points' were asked before the second reading, and passed: they aren't asked again
        public bool AskedAfter { get; set; }

        // The distances read whose found value reaches the depth asked and whose proved bound doesn't (counted atomically, though
        // only the check's own thread measures distances: its parallel proof classifies)
        public int Unsure => _unsure;

        private int _unsure;

        public void Doubt()
        {
            Interlocked.Increment(ref _unsure);
            s_unsure++;
        }
    }

    // What Judged decides once it has measured the result, with what the check learns of its shapes
    private static Diagnostic? Judging(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue,
                                       Measure outcome, Shared shared)
    {
        // A common that made nothing breaks no rule of volume: only a point in both can prove it wrong, a point of the grid or
        // of an input's face as an empty cut's are (decision 3148: the cylinder shelled with its top and side open, its seam
        // 10.5 loose, had an empty common with a box over half of it, 314 being right, passed so)
        if (rule == BooleanKind.Intersect && outcome.Count == 0)
        {
            if (ProvedToOverlap(rule, shared, fuzzyValue, 0, -1) is { } overlapping)
            {
                return overlapping;
            }
            var inA = new Measure();
            foreach (Shape shape in arguments)
            {
                inA.Add(shape);
            }
            var inB = new Measure();
            foreach (Shape shape in tools)
            {
                inB.Add(shape);
            }
            if (inA.Smallest <= 0 || inB.Smallest <= 0 || !double.IsFinite(inA.Sum) || !double.IsFinite(inB.Sum))
            {
                return null;
            }
            double smaller = Math.Min(inA.Sum, inB.Sum);
            shared.Claim(rule, inA.Sum, inB.Sum, 0, Math.Max(inA.Sum, inB.Sum) * MarginOfSize, true);
            return ProvedByInputFaces(rule, shared, fuzzyValue, smaller)
                   ?? (shared.Trustworthy && IsLoose(shared.InputTolerance, SmallestSize(arguments, tools))
                       ? ProvedToOverlap(rule, shared, fuzzyValue, 0, smaller, plainDepth: true)
                       : null);
        }
        var a = new Measure();
        foreach (Shape shape in arguments)
        {
            a.Add(shape);
        }
        var b = new Measure();
        foreach (Shape shape in tools)
        {
            b.Add(shape);
        }
        if (a.Smallest <= 0 || b.Smallest <= 0 || !double.IsFinite(a.Sum) || !double.IsFinite(b.Sum) || !double.IsFinite(outcome.Sum))
        {
            return null;
        }

        double size = Math.Max(a.Sum, b.Sum);
        // A solid of the result turned inside out, its volume negative past the measure's own noise, is never right, however
        // small (decision 3148: a shell 2 thick less a box whose top was 1e-5 below its rim, the ring between thinner than
        // the shell's tolerance, made a solid of -0.0316)
        if (outcome.Count > 0 && outcome.Smallest < -NegativeNoise * size)
        {
            return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The {Name(rule)}'s result is wrong: a solid of it is turned inside out, its volume {Figure(outcome.Smallest)}."));
        }
        (double least, double most) = Bounds(rule, a, b);
        double r = outcome.Sum;
        double margin = size * MarginOfSize;
        bool negative = outcome.Count > 0 && outcome.Smallest < -margin;
        if (r >= least - margin && r <= most + margin && !negative)
        {
            // Within the rules, but a cut that removed nothing, or a fuse that lost nothing, can still be proved wrong; and a
            // result whose tolerances say surfaces nearly touched is asked at points (decision 1924). A result as large as an
            // input says that input lies inside the other, which its own faces are asked to the inputs' tolerances (decision 2952)
            shared.Claim(rule, a.Sum, b.Sum, r, margin, outcome.Count == 0);
            return (rule switch
            {
                BooleanKind.Cut when r >= a.Sum * (1 - MarginOfSize) => ProvedToOverlap(rule, shared, fuzzyValue, 0, Math.Min(a.Sum, b.Sum)),
                BooleanKind.Intersect when r <= margin => ProvedToOverlap(rule, shared, fuzzyValue, 0, Math.Min(a.Sum, b.Sum)),
                BooleanKind.Fuse when r <= least + margin && ProvedLost(shared, fuzzyValue, Math.Min(a.Sum, b.Sum)) is { } lost => lost,
                BooleanKind.Fuse when r >= most - margin => ProvedToOverlap(rule, shared, fuzzyValue, Math.Max(0, most - r), Math.Min(a.Sum, b.Sum)),
                _ => null,
            }) ?? ProvedByPoints(rule, shared, fuzzyValue, Math.Min(a.Sum, b.Sum)) ?? ProvedByInputFaces(rule, shared, fuzzyValue, Math.Min(a.Sum, b.Sum))
              ?? ProvedInsideTools(rule, shared, fuzzyValue, Math.Min(a.Sum, b.Sum))
              ?? ProvedOfSeveral(rule, shared, fuzzyValue)
              ?? ProvedThroughEachOther(rule, shared, fuzzyValue)
              // Kerf (decision 3148): a common of loose inputs, which those proofs ask only as deep as the loose tolerance, is asked
              // at a sound input's depth for a point in both inputs and out of it: what only that tolerance could excuse isn't
              // shown right (the bowl shelled 2 at a thousandth of its size, its common with a box 1e-3 above its floor 1% short
              // after a retry with a fuzzy value, said only by boolean.loose-input)
              ?? (rule == BooleanKind.Intersect && shared.Trustworthy && IsLoose(shared.InputTolerance, SmallestSize(arguments, tools))
                  ? ProvedToOverlap(rule, shared, fuzzyValue, 0, Math.Min(a.Sum, b.Sum), plainDepth: true)
                  : null);
        }

        // Past a rule, which is rare, so this is when the dearer questions are worth asking: is it proved?
        double plain = margin;
        margin = Math.Min(margin + size * MarginOfTolerance * (shared.LargestTolerance + fuzzyValue) / Math.Cbrt(size), size * MostOfSize);
        negative = outcome.Count > 0 && outcome.Smallest < -margin;
        if ((r >= least - margin && r <= most + margin && !negative) || !shared.Trustworthy)
        {
            // Kerf (decision 3148): excused only by an input's tolerance loose beside the inputs (as boolean.loose-input says),
            // past what the fuzzy value excuses, the result isn't shown right: the points can still prove it wrong, and where they
            // don't, it fails, as nothing vouches for it. A shell whose edges were 0.83 loose, walls 0.5 thick, had a common of
            // -71 and a cut 71 larger than its object excused so (the margin 62 grown to 60,394)
            if (shared.Trustworthy && ExcusedByLooseInput(arguments, tools, outcome, least, most, plain, size, fuzzyValue, shared.InputTolerance) is { } excused)
            {
                shared.Claim(rule, a.Sum, b.Sum, r, margin, outcome.Count == 0);
                double smaller = Math.Min(a.Sum, b.Sum);
                // Within what the tolerance reaches, it could be right, but nothing vouches for it either: the points are asked
                // at a sound input's depth, the loose tolerance left out, and a point found proves it wrong (review 2: a block
                // whose one far vertex was 0.05 loose excused a common grown 0.2 on every face and a fuse missing a cube of 14)
                Diagnostic? plainly = ProvedByPoints(rule, shared, fuzzyValue, smaller, plainDepth: true)
                                      ?? (rule == BooleanKind.Intersect ? ProvedToOverlap(rule, shared, fuzzyValue, 0, smaller, plainDepth: true) : null);
                if (!excused.Past)
                {
                    return plainly;
                }
                return plainly
                       ?? ProvedByPoints(rule, shared, fuzzyValue, smaller)
                       ?? ProvedByInputFaces(rule, shared, fuzzyValue, smaller)
                       ?? ProvedInsideTools(rule, shared, fuzzyValue, smaller)
                       ?? Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                           $"{Message(rule, a, b, outcome, outcome.Count > 0 && outcome.Smallest < -plain, least, most)} Only an input's loose tolerance, {shared.InputTolerance:G3}, could excuse it, and the result is past even what that tolerance reaches, {Figure(excused.Reach)}, so it can't be shown right."));
            }
            return null;
        }
        return Diagnostic.Error(DiagnosticCode.InvalidResult, Message(rule, a, b, outcome, negative, least, most));
    }

    // Whether a result past a rule is excused only by an input's loose tolerance (decision 3148), or null where it isn't so: the
    // inputs loose as boolean.loose-input says (IsLoose, its gate), and the result past the margin the fuzzy value grows. Past
    // it by more than the tolerance's reach (ToleranceReach, returned) it can't be right; within it, it could be
    private static (double Reach, bool Past)? ExcusedByLooseInput(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, in Measure outcome,
                                                                 double least, double most, double plain, double size, double fuzzyValue,
                                                                 double inputTolerance)
    {
        if (!IsLoose(inputTolerance, SmallestSize(arguments, tools)))
        {
            return null;
        }
        double fuzzy = Math.Min(plain + size * MarginOfTolerance * fuzzyValue / Math.Cbrt(size), size * MostOfSize);
        double sum = outcome.Sum, smallest = outcome.Count > 0 ? outcome.Smallest : 0;
        bool Breaks(double by) => sum < least - by || sum > most + by || smallest < -by;
        if (!Breaks(fuzzy))
        {
            return null;
        }
        double reach = ToleranceReach(arguments, tools);
        return (reach, Breaks(fuzzy + reach));
    }

    // How much volume the inputs' tolerances could move: the volume of the zone each sub-shape's own tolerance spans, a face's
    // area times its tolerance, an edge's tube (pi t^2 times its length), a vertex's ball (review 2: each input's area times
    // its largest tolerance anywhere let one far vertex 0.05 loose on a block of 100 excuse 3000, where its ball is 5e-4; a
    // box of 10 whose eight vertices are 0.05 loose reaches 0.004). Asked only of a result past a rule
    private static double ToleranceReach(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools)
    {
        double reach = 0;
        foreach (Shape shape in arguments.Concat(tools))
        {
            foreach (Face face in shape.AllFaces())
            {
                double area = face.IntegrateArea().TryGetValue(out double measured) ? measured : double.PositiveInfinity;
                reach += global::Kerf.Engine.Topology.Brep.Tool.Tolerance(face) * area;
            }
            foreach (Edge edge in shape.AllEdges())
            {
                if (global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge))
                {
                    continue;
                }
                double t = global::Kerf.Engine.Topology.Brep.Tool.Tolerance(edge);
                double length = edge.IntegrateLength().TryGetValue(out double measured) ? measured : RoughLength(edge);
                reach += Math.PI * t * t * length;
            }
            foreach (Vertex vertex in shape.AllVertices())
            {
                double t = global::Kerf.Engine.Topology.Brep.Tool.Tolerance(vertex);
                reach += 4.0 / 3.0 * Math.PI * t * t * t;
            }
        }
        return reach;
    }

    // Kerf (decision 3685, fix-up 1): a length refused (an offset of a B-spline whose direction is undefined in a knot span a few
    // ulps wide) is taken at the curve's parameter, as OCCT measures it: within a few percent on such spans, and a reach is a
    // magnitude, so that is close enough. Infinite only where even that can't be had: an infinite reach let every rule pass,
    // so a result past them all was kept as the tolerance's, quietly
    private static double RoughLength(Edge edge)
    {
        try
        {
            double length = global::Kerf.Engine.Measurement.AbscissaPoint.Length(new EdgeCurveAdaptor(edge));
            return double.IsFinite(length) && length >= 0 ? length : double.PositiveInfinity;
        }
        catch (Exception e) when (e is UnconfirmedMeasureException || Refusal.IsFailure(e))
        {
            return double.PositiveInfinity;
        }
    }

    // A common that made nothing, or a cut that removed nothing, is wrong if there are points well inside both inputs, and for a
    // cut still in its result (decisions 1866 to 1868). The rules of volume can't see this, and it's what #1659, #1643 and #245 do.
    // Only for one input on each side, as what several mean together isn't plain; a grid of points in the boxes' overlap can miss
    // a small overlap, and then nothing is said. Two points are asked for, as a classifier can be wrong about one.
    // A fuse is as large as its inputs together only if they barely overlap: the points found stand for a volume each, and to prove
    // it wrong must stand for over twice what it lost, as a pin in a large block can be within the margin and right (decision 1881).
    private static Diagnostic? ProvedToOverlap(BooleanKind rule, Shared shared, double fuzzyValue, double lost, double smallerVolume, bool plainDepth = false)
    {
        if (!shared.OneEach)
        {
            return null;
        }
        Shape a = shared.Argument.Shape, b = shared.Tool.Shape;
        BoundingBox inA = shared.Argument.Box, inB = shared.Tool.Box;
        if (!inA.Intersects(inB))
        {
            return null;
        }
        double fromX = Math.Max(inA.Minimum.X, inB.Minimum.X), toX = Math.Min(inA.Maximum.X, inB.Maximum.X);
        double fromY = Math.Max(inA.Minimum.Y, inB.Minimum.Y), toY = Math.Min(inA.Maximum.Y, inB.Maximum.Y);
        double fromZ = Math.Max(inA.Minimum.Z, inB.Minimum.Z), toZ = Math.Min(inA.Maximum.Z, inB.Maximum.Z);
        if (!double.IsFinite(fromX + toX + fromY + toY + fromZ + toZ) || toX <= fromX || toY <= fromY || toZ <= fromZ)
        {
            return null;
        }

        // A point deep inside both has a ball of that radius inside both, and so inside the overlap of their boxes. Inputs that only
        // touch have a slab of their tolerances for an overlap, which no point can be deep in, so nothing need be classified: a
        // bottle's neck on its body took 343 points of each, a quarter of its bytes (decision 1887)
        if (smallerVolume < 0)
        {
            smallerVolume = Math.Min(VolumeOf(a), VolumeOf(b));
        }
        double size = Math.Cbrt(smallerVolume);
        if (Math.Min(toX - fromX, Math.Min(toY - fromY, toZ - fromZ)) < 2 * OverlapDepth * size)
        {
            return null;
        }

        Classified classifyA = shared.Argument, classifyB = shared.Tool;
        // A cut's result is asked whether it still holds a point in both; a common of nearly nothing, whether it holds one at all
        // (decision 2822: spheres of radius 100, 1e-6 to 5e-6 apart, the second's axis along y and its seam at -z, had a
        // common of 9e-10 that passed, its faces' points all within the offset of the other's boundary)
        // (asked of loose inputs at a sound input's depth, decision 3148, a common is asked for a point in both inputs and
        // deep out of it, whatever its size)
        bool missing = plainDepth && rule == BooleanKind.Intersect && !shared.Result.Box.IsEmpty;
        bool sliver = rule == BooleanKind.Intersect && !shared.Result.Box.IsEmpty && !missing;
        Classified? classifyResult = rule == BooleanKind.Cut || sliver || missing ? shared.Result : null;
        double depth = -1;
        int found = 0, hidden = 0;
        Point3D first = default, hiddenAt = default;
        double cell = (toX - fromX) * (toY - fromY) * (toZ - fromZ) / Math.Pow(OverlapGrid + 1, 3);
        double needed = Math.Max(2, 2 * lost / cell + 1);

        // Null to go on looking, the error once enough points are found, and Passed once a point proves the result may be right
        Diagnostic? Ask(in Point3D point)
        {
            if (!classifyA.Inside(point) || !classifyB.Inside(point))
            {
                return null;
            }
            // Inside both and gone from the result: the cut did remove something, however small (a small hole in a large block);
            // inside both and in a common: it holds the overlap, however small
            if (missing && classifyResult!.Inside(point))
            {
                return null;
            }
            if (!missing && classifyResult is not null && classifyResult.Inside(point) == sliver)
            {
                return Passed;
            }
            if (depth < 0)
            {
                if (!shared.Trustworthy)
                {
                    return Passed;
                }
                // A cut that removed nothing is asked deep in its inputs by their own tolerances, and deep in the result by its
                // tolerances (decision 2433): a result's tolerance says where its own boundary is unsure, not where the inputs
                // overlap, and #1496's tubes, bent at 24 and 24.5, had a cut that removed nothing with a vertex of 0.25, whose ten
                // times took a depth of 2.5 in walls 3 thick, so no point could be asked and the success passed
                // Kerf (decision 3148): asked of an empty common of loose inputs, the depth a sound input's, the tolerance left out:
                // an emptiness only the loose tolerance could excuse isn't shown right
                depth = plainDepth ? OverlapDepth * size + MarginOfTolerance * fuzzyValue
                    : OverlapDepth * size + MarginOfTolerance * ((classifyResult is null ? shared.LargestTolerance : shared.InputTolerance) + fuzzyValue);
            }
            // Deep inside both, so it can't be tolerance or a touch; and for a cut deep in the result past its tolerances
            if (!Deep(point, a, depth, shared.Reading) || !Deep(point, b, depth, shared.Reading))
            {
                return null;
            }
            if (missing && !Deep(point, classifyResult!.Shape, depth, shared.Reading))
            {
                return null;
            }
            if (!missing && classifyResult is not null && !sliver && !Deep(point, classifyResult.Shape, depth + 2 * shared.ResultTolerance, shared.Reading))
            {
                // Kerf (decision 2944): deep in the result by the inputs' tolerances, and not by the result's own, the point is
                // hidden only by a tolerance the result grew for itself, which can't make a cut that removed nothing right: a
                // sphere less a box over half of it, whose vertex grew to 49.9, was passed so, invalid
                if (shared.ResultTolerance > shared.InputTolerance + fuzzyValue && Deep(point, classifyResult.Shape, depth, shared.Reading) && hidden++ == 0)
                {
                    hiddenAt = point;
                }
                return null;
            }
            if (found++ == 0)
            {
                first = point;
            }
            if (found < needed)
            {
                return null;
            }
            string at = LocalFrame.Said(first, Figure);
            return Diagnostic.Error(DiagnosticCode.InvalidResult, rule switch
            {
                BooleanKind.Intersect when plainDepth => $"The common's result can't be shown right: {(missing ? "the point " + at + " and others are inside both inputs and not in it" : "it's empty, but the point " + at + " and others are inside both inputs")}, and only an input's loose tolerance, {Figure(shared.InputTolerance)}, could excuse it.",
                BooleanKind.Intersect => $"The common's result is wrong: it's {(sliver ? "nearly " : "")}empty, but the point {at} and others are inside both inputs{(sliver ? " and not in it" : "")}.",
                BooleanKind.Cut => $"The cut's result is wrong: it removed nothing, but the point {at} and others are inside the tool and still in the result.",
                _ => $"The fuse's result is wrong: it's as large as its inputs together, but the point {at} and others are inside both of them.",
            });
        }

        for (int i = 1; i <= OverlapGrid; i++)
        {
            for (int j = 1; j <= OverlapGrid; j++)
            {
                for (int k = 1; k <= OverlapGrid; k++)
                {
                    var point = new Point3D(fromX + (toX - fromX) * i / (OverlapGrid + 1), fromY + (toY - fromY) * j / (OverlapGrid + 1),
                                            fromZ + (toZ - fromZ) * k / (OverlapGrid + 1));
                    if (Ask(point) is { } said)
                    {
                        return ReferenceEquals(said, Passed) ? null : said;
                    }
                }
            }
        }

        // A grid can miss an overlap that's thin, or that turns about an axis between its points: #1629's thread, a groove 0.35 deep
        // round a bore, has one point of 343 in both, and its empty common passed. So for a common or a cut, points just inside the
        // inputs' faces too, twice the depth in from each, the tool's first (decision 2104)
        if (rule == BooleanKind.Fuse)
        {
            return null;
        }
        if (Hidden() is { } hiddenGrid)
        {
            return hiddenGrid;
        }
        foreach ((Shape own, BoundingBox otherBox) in new[] { (b, inA), (a, inB) })
        {
            if (own.AllFaces().Length > FacesLooked)
            {
                continue;
            }
            foreach (Face face in own.AllFaces())
            {
                if (face.BoundsOrThrow(optimal: false) is var faceBox && (faceBox.IsEmpty || !faceBox.Intersects(otherBox)
                                                          || !(faceBox.Minimum.DistanceTo(faceBox.Maximum) <= UnboundedFace)))
                {
                    continue;
                }
                FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
                if (!double.IsFinite(fromU + toU + fromV + toV))
                {
                    continue;
                }
                FaceClassifier2D inFace = shared.FaceClassifiers.Of(face);
                double inwards = face.Orientation == Orientation.Reversed ? 1 : -1;
                for (int i = 1; i <= FaceGrid; i++)
                {
                    for (int j = 1; j <= FaceGrid; j++)
                    {
                        double u = fromU + (toU - fromU) * i / (FaceGrid + 1), v = fromV + (toV - fromV) * j / (FaceGrid + 1);
                        if (inFace.Perform(new Point2D(u, v)) != Containment.In)
                        {
                            continue;
                        }
                        surface.D1(u, v, out Point3D onFace, out Vector3D du, out Vector3D dv);
                        Vector3D normal = du.Cross(dv);
                        double length = normal.Magnitude;
                        if (!(length > Tolerances.Linear) || !otherBox.Contains(onFace))
                        {
                            continue;
                        }
                        // The depth is known only once a point has been found inside both: until then, a step of the least it can be
                        double step = 2 * (depth > 0 ? depth : OverlapDepth * size);
                        if (Ask(onFace.Translated(normal * (inwards * step / length))) is { } said)
                        {
                            return ReferenceEquals(said, Passed) ? null : said;
                        }
                    }
                }
            }
        }
        return Hidden();

        // Two points hidden so, and none deep past the result's tolerance: the check can't vouch for the cut
        Diagnostic? Hidden() => hidden >= 2
            ? Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The cut's result can't be shown right: it removed nothing, but the point {LocalFrame.Said(hiddenAt, Figure)} and others are inside the tool and still in the result, and its tolerance, {Figure(shared.ResultTolerance)}, which its inputs' don't explain, is too large to tell."))
            : null;
    }

    // Where each input's faces lie against the other input says where they lie against the result (unit 15AM): a point of one
    // input's face outside the other is on a fuse's boundary, and one inside the other is inside the fuse; inside the other it's
    // on a common's boundary, and outside the other it's outside the common; and a cut's boundary is its object's faces outside
    // the tool and its tool's inside the object, the rest of each being outside it. OCCT #344's fuse of two plates, valid and
    // inside every rule, lost a piece of the first less the second, 4,283 of 66,604 (decision 2311); bug25983_1's fuse of a
    // sweep and its mirror image is 32.8 for 54.0. Their faces are past decision 1924's limit or their tolerances under its
    // threshold, and the part lost was the larger input's or the fuse inside its rules, which decision 1937's proof doesn't ask.
    // So each face of each input is asked at the points of a 2 by 2 grid over its parameters that are inside it, and two whose
    // classifications disagree, each deep in or out of the other input and of the result, prove the result wrong. A distance is
    // measured only where they disagree, so a result that's right costs classifications alone. For inputs of one solid each,
    // and for a cut of one solid by several (decision 2944): a compound's solids that share faces don't classify as one
    // (bug693's compound of three, whose common and cut are right, had points of their faces taken for outside it), so a cut's
    // tools are asked one by one, as what they are together: the object's faces against the tools' union, and each tool's
    // faces against the object less the other tools, at one point each, the middle of its parameters, as several tools have
    // many faces between them (a thread's screw, 130) and points through the object's box are asked too (ProvedInsideTools)
    private static Diagnostic? ProvedByInputFaces(BooleanKind rule, Shared shared, double fuzzyValue, double smallerVolume)
    {
        bool several = !shared.OneEach && rule == BooleanKind.Cut && shared.OneArgument;
        if (!(shared.OneEach || several) || shared.Argument.Shape.SubShapes<Solid>().Count() != 1
            || shared.ToolsClassified.Any(static t => t.Shape.SubShapes<Solid>().Count() != 1))
        {
            return null;
        }

        ResultBoundary boundary = shared.Boundary;
        Classified result = shared.Result;
        bool empty = result.Box.IsEmpty;
        // What's surely on each input's boundary, as for the result's: a point of one input's face on the other's is skipped
        // without a classification, which on a boundary is the dearest kind (a box cut by itself: 18 KB a point)
        Classified[] tools = shared.ToolsClassified;
        var onArgument = new ResultBoundary(shared.Argument.Shape, shared.FaceClassifiers);
        ResultBoundary[] onTools = [.. tools.Select(t => new ResultBoundary(t.Shape, shared.FaceClassifiers))];
        // Each input's faces with what they're asked against: the other input; for several tools, the object's against their
        // union, and a tool's against the object less the others
        var asks = new List<(Classified Own, Side Other, bool IsArgument, ResultBoundary[] OtherBoundaries)>
        {
            (shared.Argument, several ? Side.Union(tools) : Side.Of(tools[0]), true, onTools),
        };
        for (int t = 0; t < tools.Length; t++)
        {
            Classified[] others = [.. tools.Where((_, k) => k != t)];
            ResultBoundary[] near = [onArgument, .. onTools.Where((_, k) => k != t)];
            asks.Add((tools[t], Side.Less(shared.Argument, others), false, near));
        }

        // The points to classify, in the order they're asked: which they are depends on no classification (unit 15AR). What
        // working out a face's points throws is kept in its place, and thrown when the points before it have been judged, as
        // it was thrown then; nothing after it is asked
        List<(Point3D Point, bool IsArgument, Exception? Failed)> points = [];
        List<Side> pointSides = [];
        // Whether each point is on the result's boundary, known without classifying it against the result
        List<bool> pointHeld = [];
        // The face each point is on, for decision 2952's points asked again
        List<Face?> pointFaces = [];
        foreach ((Classified own, Side other, bool isArgument, ResultBoundary[] otherBoundaries) in asks)
        {
            // Where a face outside the other input must be outside the result, a face clear of the other's box has nothing to
            // ask: a common's, and a cut's tool's. The users' commons of a small part with one of 237 faces were most of the cost
            bool outsideIsOut = rule == BooleanKind.Intersect || (rule == BooleanKind.Cut && !isArgument);
            foreach (Face face in own.Shape.AllFaces())
            {
                // A face of the input that's one of the result's is on its boundary all over, which is right only where the
                // input's face belongs on it: so it's asked at one point against the other input alone (kernel decision 2944's
                // review: a thread's screw kept its inner wall in the result, deep inside the core that should have cut it
                // away, and the wall, being the result's, was never asked). Its own bounds, from its wires; a face with none,
                // such as an infinite plane, has nothing to sample. A face clear of the other input's box is outside it all
                // over, so is one answer, asked at one point
                bool kept = boundary.Has(face);
                try
                {
                    BoundingBox faceBox = face.BoundsOrThrow(optimal: false);
                    bool clear = !other.Intersects(faceBox);
                    if (faceBox.IsEmpty || !(faceBox.Minimum.DistanceTo(faceBox.Maximum) <= UnboundedFace) || (outsideIsOut && clear))
                    {
                        continue;
                    }
                    FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
                    if (!double.IsFinite(fromU + toU + fromV + toV))
                    {
                        continue;
                    }

                    FaceClassifier2D inFace = shared.FaceClassifiers.Of(face);
                    ResultBoundary.Here onIt = boundary.Near(face, surface);
                    ResultBoundary.Here[] onOther = [.. otherBoundaries.Select(b => b.Near(face, surface))];
                    int asked = 0, grid = several ? 1 : InputFaceGrid;
                    for (int i = 1; i <= grid && !((clear || kept) && asked > 0); i++)
                    {
                        for (int j = 1; j <= grid && !((clear || kept) && asked > 0); j++)
                        {
                            double u = fromU + (toU - fromU) * i / (grid + 1), v = fromV + (toV - fromV) * j / (grid + 1);
                            var uv = new Point2D(u, v);
                            // On the other input's boundary it can't be deep in or out of it, so says nothing
                            if (inFace.Perform(uv) != Containment.In || onOther.Any(o => o.HoldsInFace(uv)))
                            {
                                continue;
                            }
                            Point3D point = surface.Value(u, v);
                            asked++;
                            if (onOther.Any(o => o.HoldsOnPlane(point)))
                            {
                                continue;
                            }
                            // On the result's boundary: right only where the face belongs on it, which the other input says.
                            // These were passed over as agreeing, and a leftover column of the blank inside a thread's core,
                            // bounded by the box's own top and bottom and the screw's inner wall, was passed so
                            bool held = kept || onIt.HoldsInFace(uv) || onIt.HoldsOnPlane(point);
                            points.Add((point, isArgument, null));
                            pointSides.Add(other);
                            pointHeld.Add(held);
                            pointFaces.Add(face);
                        }
                    }
                }
                catch (Exception failed)
                {
                    // What a face's classifier made before it failed may be part made: not handed on (decision 3124)
                    shared.Fail();
                    points.Add((default, isArgument, failed));
                    pointSides.Add(other);
                    pointHeld.Add(false);
                    pointFaces.Add(null);
                    goto Collected;
                }
            }
        }

    Collected:
        // Each point against the other input and, off its boundary, against the result: in parallel where the check's volumes
        // are (ParallelVolumes), each thread with classifiers of its own, then judged in order as below. Several tools are
        // asked one point at a time
        (Containment Other, Containment Result, Exception? Failed)[]? sides = several ? null : InParallel(points, pointHeld, shared, empty);

        // The inputs are validated, and the depth measured, only once a point disagrees: a result that's right is never asked
        // either, and validating the inputs was the largest part of the proof's cost on small Booleans (unit 15AM)
        double depth = -1, inputDepth = -1, fineDepth = -1;
        int found = 0, hidden = 0;
        string said = "", hiddenSaid = "";
        // Kerf (decision 2952): whether the first point found was found by an input's claim, and the faces of a claimed input
        // where a point disagreed too shallowly to tell, to be asked again more finely
        bool claimed = false, claimedIsArgument = false;
        List<(Face Face, Side Other, bool IsArgument)> shallow = [];

        // A point of an input the result says is inside the other, outside the other by more than ten times the inputs'
        // tolerances, proves the claim false, wherever the result holds it: the claim is decided by the inputs alone (decision
        // 2952). Decision 2952 excused a point the result held on its boundary up to the result's own tolerance, which a vertex
        // grown to 1.2e-3 or a fuzzy value as large as the inputs' offset made as large as the claim's error (decision 2822)
        bool Fine(in Point3D point, Side other, bool onResult)
        {
            if (fineDepth < 0)
            {
                BoundingBox both = shared.Argument.Box.Union(shared.Tool.Box);
                fineDepth = ContainedFloor * both.Minimum.DistanceTo(both.Maximum);
            }
            // The inputs' tolerance where the point is, not their largest anywhere
            double depthHere = MarginOfTolerance * (shared.ToleranceAt(point) + fuzzyValue) + fineDepth;
            return other.Deep(point, depthHere) && (empty || onResult || result.Deep(point, depthHere));
        }

        Diagnostic Wrong() => Diagnostic.Error(DiagnosticCode.InvalidResult, $"The {Name(rule)}'s result is wrong: {(claimed ? shared.ClaimOf(rule, claimedIsArgument) + ", but " : "")}{said}.");

        string Where(in Point3D point, bool isArgument, bool inOther, int expected, bool onResult)
        {
            string what = expected switch
            {
                0 => "aren't on its boundary",
                1 => onResult ? "are on its boundary, not inside it" : "are outside it",
                _ => onResult ? "are on its boundary, not outside it" : "are inside it",
            };
            return $"the point {LocalFrame.Said(point, Figure)} and others, on {(isArgument ? "the object's" : "the tool's")} faces {(inOther ? "inside" : "outside")} the other input, {what}";
        }

        for (int k = 0; k < points.Count; k++)
        {
            (Point3D point, bool isArgument, Exception? unasked) = points[k];
            if (unasked is not null)
            {
                ExceptionDispatchInfo.Throw(unasked);
            }
            Side other = pointSides[k];
            Containment side, inResult;
            if (sides is null)
            {
                side = other.Quick(point);
                inResult = side == Containment.On ? Containment.Unknown : pointHeld[k] ? Containment.On : empty ? Containment.Out : result.Quick(point);
            }
            else
            {
                (side, inResult, Exception? failed) = sides[k];
                if (failed is not null)
                {
                    ExceptionDispatchInfo.Throw(failed);
                }
            }

            // On the other input's boundary it's within a tolerance of it, so can't be deep
            if (side == Containment.On)
            {
                continue;
            }
            bool inOther = side == Containment.In;
            // On the result's boundary (0), inside it (1) or outside it (-1)
            int expected = rule switch
            {
                BooleanKind.Fuse => inOther ? 1 : 0,
                BooleanKind.Intersect => inOther ? 0 : -1,
                _ => isArgument ? (inOther ? -1 : 0) : (inOther ? 0 : -1),
            };
            // UNKNOWN can't be vouched for, so it counts against the result: the classifier never gives it here (StateOf
            // tries the points beside, then throws), and it stands for "not asked" only where the point is on the other
            // input's boundary, passed over above. On the result's boundary where the point belongs inside or outside it
            // disagrees too (decision 2944's review): a right result's boundary is made of the inputs' faces on the right
            // side of the other input, so it's at least as far from the point as the other input's boundary is, and the
            // point is asked only if that's deep
            bool onResult = inResult == Containment.On;
            if (onResult && expected != 0 && !empty && result.Deep(point, 2 * (shared.InputTolerance + fuzzyValue) + Tolerances.Linear, excusing: true))
            {
                // On the result's boundary by its parameters or its classifier, but not in 3D: a face's 2D classifier can hold
                // a point it shouldn't (a sphere's degenerate face at its pole held a point 18.75 from the result, and refused a
                // right cut), so the boundary is believed only where the point is within the inputs' tolerances of it. A point
                // held so is classified against the result after all; one the classifier put on it says nothing
                if (!pointHeld[k])
                {
                    // Kerf (decision 2952): said nothing of by the classifier, but a claimed input's face is asked again on
                    // the finer grid, where each point is measured: a common of spheres of radius 1, 1e-4 apart, that was the
                    // whole first sphere had its coarse points so, and passed
                    if (shared.ClaimedHere(inOther, isArgument) && pointFaces[k] is { } unsaidFace && !shallow.Exists(f => f.Face.IsSame(unsaidFace)))
                    {
                        shallow.Add((unsaidFace, other, isArgument));
                    }
                    continue;
                }
                inResult = result.Quick(point);
                onResult = inResult == Containment.On;
                if (onResult)
                {
                    continue;
                }
            }
            bool disagrees = inResult == Containment.Unknown || expected switch
            {
                0 => !onResult,
                1 => inResult != Containment.In,
                _ => inResult != Containment.Out,
            };
            if (!disagrees)
            {
                continue;
            }
            if (depth < 0)
            {
                if (!shared.Trustworthy)
                {
                    return null;
                }
                depth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * (shared.LargestTolerance + fuzzyValue);
                inputDepth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * (shared.InputTolerance + fuzzyValue);
            }
            string where = Where(point, isArgument, inOther, expected, onResult);
            // A point on the result's boundary is deep from it by no measure, and its distance from the other input's is what says
            // the result is wrong
            if (!other.Deep(point, depth) || (!empty && !onResult && !result.Deep(point, depth)))
            {
                if (shared.ClaimedHere(inOther, isArgument) && pointFaces[k] is { } claimedFace)
                {
                    if (Fine(point, other, onResult))
                    {
                        if (found++ == 0)
                        {
                            said = where;
                            claimed = !inOther;
                            claimedIsArgument = isArgument;
                        }
                        if (found >= 2)
                        {
                            return Wrong();
                        }
                        // Its face is asked again on the finer grid for a second: a ball of radius 2 on a filleted box's
                        // corner patch, moved 1e-5 out along the diagonal, cut to nothing, had one coarse point 9.7e-6 out of
                        // the box and no other, and passed (review 1 of lane U5; decision 2822)
                        if (!shallow.Exists(f => f.Face.IsSame(claimedFace)))
                        {
                            shallow.Add((claimedFace, other, isArgument));
                        }
                        continue;
                    }
                    if (!shallow.Exists(f => f.Face.IsSame(claimedFace)))
                    {
                        shallow.Add((claimedFace, other, isArgument));
                    }
                }
                // Kerf (decision 2944): deep by the inputs' own tolerances and not by the result's, the point disagrees only
                // within a tolerance the result grew for itself, which can't make it right: a cut whose vertex grew to 2.07, as
                // large as the hole it lost, was passed so
                if (inputDepth < depth && other.Deep(point, inputDepth) && (empty || onResult || result.Deep(point, inputDepth)) && hidden++ == 0)
                {
                    hiddenSaid = where;
                }
                continue;
            }

            if (found++ == 0)
            {
                said = where;
            }
            if (found >= 2)
            {
                return Wrong();
            }
        }

        // Kerf (decision 2952): a claimed input's face where a point was outside the other too shallowly to tell is asked again
        // on a finer grid, its points outside the other alone, for points deep enough: the crescent of two spheres 1e-3 apart
        // is 4.3e-4 thick at the coarse grid's points and 1e-3 where it is thickest. Only where such a point was met, so a right
        // result costs nothing more. And where the result is as large as both inputs, of one volume to the margin (two spheres
        // 1e-3 apart, whose common came back the whole of the second: none of the second's coarse points lay where it pokes
        // out of the first), every face of each, up to 8, is asked so: a part and a boss on it are never of one volume
        if (((shared.ClaimsArgumentInside && shared.ClaimsToolInside) || shared.NearlyOne) && found + hidden < 2)
        {
            foreach (var (own, _, isArgument, _) in asks)
            {
                var faces = own.Shape.AllFaces();
                if (faces.Length > ContainedFaces)
                {
                    continue;
                }
                foreach (Face face in faces)
                {
                    if (!shallow.Exists(f => f.Face.IsSame(face)))
                    {
                        shallow.Add((face, asks[isArgument ? 0 : 1].Other, isArgument));
                    }
                }
            }
        }
        foreach ((Face face, Side other, bool isArgument) in shallow.Take(2 * ContainedFaces))
        {
            FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
            if (!double.IsFinite(fromU + toU + fromV + toV))
            {
                continue;
            }
            FaceClassifier2D inFace = shared.FaceClassifiers.Of(face);
            // On the other input's boundary a point can't be outside it: passed over without a classification, the dearest
            // kind there (a box and its copy)
            ResultBoundary.Here[] onOther = [.. asks[isArgument ? 0 : 1].OtherBoundaries.Select(b => b.Near(face, surface))];
            for (int i = 1; i <= ContainedGrid; i++)
            {
                for (int j = 1; j <= ContainedGrid; j++)
                {
                    double u = fromU + (toU - fromU) * i / (ContainedGrid + 1), v = fromV + (toV - fromV) * j / (ContainedGrid + 1);
                    if (inFace.Perform(new Point2D(u, v)) != Containment.In)
                    {
                        continue;
                    }
                    var uv = new Point2D(u, v);
                    if (onOther.Any(o => o.HoldsInFace(uv)))
                    {
                        continue;
                    }
                    Point3D point = surface.Value(u, v);
                    if (onOther.Any(o => o.HoldsOnPlane(point)))
                    {
                        continue;
                    }
                    // Outside the other where the result says this input lies inside it; inside the other where it says the
                    // inputs don't overlap
                    Containment sideOfOther = other.Quick(point);
                    bool inOther = sideOfOther == Containment.In;
                    if ((sideOfOther != Containment.Out && !inOther) || !shared.ClaimedHere(inOther, isArgument))
                    {
                        continue;
                    }
                    int expected = rule switch
                    {
                        BooleanKind.Fuse => inOther ? 1 : 0,
                        BooleanKind.Intersect => inOther ? 0 : -1,
                        _ => isArgument ? (inOther ? -1 : 0) : (inOther ? 0 : -1),
                    };
                    Containment inResult = empty ? Containment.Out : result.Quick(point);
                    bool onResult = inResult == Containment.On;
                    bool disagrees = inResult == Containment.Unknown || expected switch
                    {
                        0 => !onResult,
                        1 => inResult != Containment.In,
                        _ => inResult != Containment.Out,
                    };
                    if (!disagrees || !Fine(point, other, onResult))
                    {
                        continue;
                    }
                    if (found++ == 0)
                    {
                        said = Where(point, isArgument, inOther, expected, onResult);
                        claimed = !inOther;
                        claimedIsArgument = isArgument;
                    }
                    if (found >= 2)
                    {
                        return Wrong();
                    }
                }
            }
        }
        if (found + hidden >= 2 && hidden > 0)
        {
            return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The {Name(rule)}'s result can't be shown right: {(found > 0 ? said : hiddenSaid)}, and its tolerance, {Figure(shared.ResultTolerance)}, which its inputs' don't explain, is too large to tell."));
        }
        return null;
    }

    // Kerf (decision 2944): a shell of a result's solid that bounds no volume is a membrane, and no Boolean of solids makes one:
    // its solid's volume leaves it out, and a classifier may read points beside it as outside. A thread's sleeve near a touch
    // kept the blank whole, its volume right for the blank, with the screw's 39 faces inside it as such a shell, their faces
    // internal where the solid builder couldn't use them, valid to the solid check, and the cut's points inside the screw read
    // as removed. So a result's faces that are internal where no input's are, or a shell of a solid of several that bounds no
    // volume (under a millionth of its area to the power 3/2; a sphere's is about a tenth, and only a cavity thinner than about
    // 2e-6 of its width would be), prove it wrong. A solid of one shell has none to measure
    private static Diagnostic? Membrane(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        static bool HasInternal(Shape shape) => shape.SubShapes<Face>().Any(static f => f.Orientation == Orientation.Internal);

        foreach (Solid solid in result.SubShapes<Solid>())
        {
            if (solid.ChildCount < 2 && !HasInternal(solid))
            {
                continue;
            }
            foreach (Shell shell in solid.SubShapes<Shell>())
            {
                if (HasInternal(shell))
                {
                    if (arguments.Concat(tools).Any(HasInternal))
                    {
                        continue;
                    }
                    return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                        $"The {Name(rule)}'s result is wrong: it has a shell of {shell.SubShapes<Face>().Count()} faces left inside it, which no input had."));
                }
                if (solid.ChildCount < 2)
                {
                    continue;
                }
                double area = MeasureOperations.AreaOrNaN(shell, Measured);
                double volume = Math.Abs(shell.IntegrateVolumeOrThrow(Measured));
                if (area > 0 && volume < 1e-6 * Math.Pow(area, 1.5))
                {
                    return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                        $"The {Name(rule)}'s result is wrong: a shell of {shell.SubShapes<Face>().Count()} faces inside it, of area {Figure(area)}, bounds no volume."));
                }
            }
        }
        return null;
    }

    // Kerf (decision 84804): a fuse of more than two is asked for two solids of its result that go through each other, by points
    // deep inside both. The volume rule takes the inputs together, so what one tool lost to the object hid that another was left
    // whole through it: a ring joined to one wire and crossed by another, 9.095 too large, passed (issue 224). No two solids of a
    // result share a point, however many inputs made it, so this needs no tool singled out. It looks only for proof of a wrong
    // result, so a point the classifier can't decide is passed over: it shows nothing, and mustn't refuse a sound union
    private static Diagnostic? ProvedThroughEachOther(BooleanKind rule, Shared shared, double fuzzyValue)
    {
        if (rule != BooleanKind.Fuse || shared.OneEach)
        {
            return null;
        }
        Shape[] solids = [.. shared.Result.Shape.AllSolids().Select(static solid => solid.AsShape())];
        if (solids.Length < 2)
        {
            return null;
        }
        BoundingBox[] boxes = [.. solids.Select(static solid => solid.BoundsOrThrow(optimal: false))];
        var sizes = new double?[solids.Length];
        double least = MarginOfTolerance * (shared.InputTolerance + fuzzyValue);
        double Size(int i) => sizes[i] ??= OverlapDepth * Math.Cbrt(VolumeOf(solids[i]));
        using var crossing = new SolidsCrossing(solids, boxes, Size);
        bool DeepIn(int i, in Point3D point, double depth) => KnownInside(crossing.Classifier(i), point) && Deep(point, solids[i], depth, shared.Reading);
        foreach (var (i, j) in crossing.Near())
        {
            Cancellation.ThrowIfRequested();
            int found = 0;
            foreach (Point3D point in crossing.Points(i, j, least))
            {
                double depth = Math.Min(Size(i), Size(j)) + least;
                // The inputs' own validity last, as it costs the most and a sound union never comes to it
                if (DeepIn(i, point, depth) && DeepIn(j, point, depth) && ++found == 2)
                {
                    return !shared.Trustworthy ? null : Diagnostic.Error(DiagnosticCode.InvalidResult,
                        $"The fuse's result is wrong: two of its solids go through each other, the point {LocalFrame.Said(point, Figure)} and others inside both, so one of the inputs wasn't joined.");
                }
            }
        }
        return null;
    }

    // Kerf (decision 2944): a cut of one solid by several, whose result keeps faces of its tools, can have them all on its
    // boundary and still be wrong, as the faces' own points can't show: a thread's sleeve whose screw's faces were kept but
    // whose material between them wasn't cut, 188.7 for 103.4, valid, with the tools' faces all in the result. So points
    // through the object's box are asked too, as decision 1924's are for one tool (ProvedByPoints): inside the object and
    // outside every tool must be in the result, and inside a tool out of it; two that disagree, deep in or out of the
    // object, the tools' union and the result, prove it wrong, and two hidden only by a tolerance the result grew for itself
    // mean it can't be shown right
    private static Diagnostic? ProvedInsideTools(BooleanKind rule, Shared shared, double fuzzyValue, double smallerVolume)
    {
        if (rule != BooleanKind.Cut || shared.OneEach || !shared.OneArgument)
        {
            return null;
        }
        BoundingBox box = shared.Argument.Box;
        if (box.IsEmpty)
        {
            return null;
        }
        Point3D from = box.Minimum, to = box.Maximum;
        if (!double.IsFinite(from.X + from.Y + from.Z + to.X + to.Y + to.Z))
        {
            return null;
        }

        Side tools = Side.Union(shared.ToolsClassified);
        Classified result = shared.Result;
        double depth = -1, inputDepth = -1;
        int found = 0, hidden = 0;
        Point3D first = default, hiddenAt = default;
        bool firstShould = false, hiddenShould = false;
        for (int i = 1; i <= InsideGrid; i++)
        {
            for (int j = 1; j <= InsideGrid; j++)
            {
                for (int k = 1; k <= InsideGrid; k++)
                {
                    var point = new Point3D(from.X + (to.X - from.X) * i / (InsideGrid + 1), from.Y + (to.Y - from.Y) * j / (InsideGrid + 1),
                                            from.Z + (to.Z - from.Z) * k / (InsideGrid + 1));
                    Containment inArgument = shared.Argument.Quick(point);
                    if (inArgument != Containment.In)
                    {
                        continue;
                    }
                    Containment inTools = tools.Quick(point);
                    if (inTools == Containment.On)
                    {
                        continue;
                    }
                    bool should = inTools == Containment.Out;
                    Containment inResult = result.Box.IsEmpty ? Containment.Out : result.Quick(point);
                    if (inResult == Containment.On || should == (inResult == Containment.In))
                    {
                        continue;
                    }
                    if (depth < 0)
                    {
                        if (!shared.Trustworthy)
                        {
                            return null;
                        }
                        depth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * (shared.LargestTolerance + fuzzyValue);
                        inputDepth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * (shared.InputTolerance + fuzzyValue);
                    }
                    if (!shared.Argument.Deep(point, inputDepth) || !tools.Deep(point, inputDepth))
                    {
                        continue;
                    }
                    if (shared.Argument.Deep(point, depth) && tools.Deep(point, depth) && (result.Box.IsEmpty || result.Deep(point, depth)))
                    {
                        if (found++ == 0)
                        {
                            (first, firstShould) = (point, should);
                        }
                        if (found >= 2)
                        {
                            string at = LocalFrame.Said(first, Figure);
                            return Diagnostic.Error(DiagnosticCode.InvalidResult, firstShould
                                ? $"The cut's result is wrong: the point {at} and others, inside the object and outside every tool, aren't in it."
                                : $"The cut's result is wrong: the point {at} and others, inside the object and a tool, are in it.");
                        }
                    }
                    else if (inputDepth < depth && !result.Box.IsEmpty && result.Deep(point, inputDepth) && hidden++ == 0)
                    {
                        (hiddenAt, hiddenShould) = (point, should);
                    }
                }
            }
        }
        if (found + hidden >= 2 && hidden > 0)
        {
            Point3D at = found > 0 ? first : hiddenAt;
            bool should = found > 0 ? firstShould : hiddenShould;
            return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The cut's result can't be shown right: the point {LocalFrame.Said(at, Figure)} and others, inside the object and {(should ? "outside every tool, aren't in it" : "a tool, are in it")}, and its tolerance, {Figure(shared.ResultTolerance)}, which its inputs' don't explain, is too large to tell."));
        }
        return null;
    }

    // Kerf (decision 2955): how far a result's exact edges' tolerance may grow past its inputs' before it is said, as a factor
    // of their largest tolerance (at least the kernel's confusion, 1e-7), and as a part of the result's box's diagonal
    private const double GrownFactor = 300;
    private const double GrownOfSize = 1e-7;

    // The warning that a result's exact edges' tolerance grew far past its inputs' (decision 2955): two spheres 1e-3 apart
    // (OCCT #1766) made a lens and a union whose section circles grew to 5e-4 from the inputs' 1e-7 to take in the poles,
    // right only to that. Edges, not vertices: a vertex grows where crossings are brought to one point, as a T of two
    // cylinders' did to 5.3e-4 with its edges at 1.5e-7, and says only where that point is. Exact edges (lines, circles and
    // conics), not approximated ones: a B-spline section's tolerance is its approximation's error, as everyday work makes
    // (1.3e-4 widening a hole from a tube's bore), where an exact curve's grown tolerance says something near it was pulled
    // onto it
    internal static Diagnostic? ToleranceGrowth(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        if (result.IsDefault || !result.Children.Any())
        {
            return null;
        }
        double grown = ExactEdgesTolerance(result);
        double inputs = Math.Max(LargestTolerance(arguments, tools, null), Tolerances.Linear);
        if (!(grown >= GrownFactor * inputs))
        {
            return null;
        }
        BoundingBox box = result.BoundsOrThrow(optimal: false);
        double size = box.IsEmpty ? 0 : box.Minimum.DistanceTo(box.Maximum);
        if (!(grown >= GrownOfSize * size))
        {
            return null;
        }
        return Diagnostic.Warning(BooleanDiagnostics.ToleranceGrown, string.Create(CultureInfo.InvariantCulture,
            $"The tolerance of the result's exact edges is {grown:G2}, grown from its inputs' {inputs:G2}: its faces meet, and its volume and area are sure, only to within that. Inputs nearly coincident make such results."));
    }

    // How large a part of a result's size, its geometry's box without tolerance, its edges' tolerance grown by the Boolean may
    // be before nothing can be shown of it (decision 2821): a hemisphere of radius 100 fused with its copy 1e-4 along (1, 1, 1)
    // had its edges at 199, a third of it missing, and passed with only `boolean.tolerance-grown`; a ball of radius 25 cut off a
    // box's face 5e-6 from it had edges at 50, two thirds of its 75, right by volume but nothing after it was: a hole drilled
    // through removed nothing, a block fused to it lost their overlap (review 3 of lane U5). A tenth, of the box without
    // tolerance: the box with it grows by twice the tolerance each way, which bounds the ratio below 0.29, and a threshold of
    // three tenths over it never fired (review 3). Right results reach 2% (a hole through a sphere fused with its copy, a
    // vertex; vertices aren't counted), and OCCT's corpus has results of tolerances up to twice their size that pass, from
    // inputs as loose, which the growth past 300 times the inputs' leaves alone
    private const double LooseOfSize = 0.1;

    // A result whose edges' tolerance the Boolean grew past 300 times its inputs' and past a tenth of its size: refused, as no
    // point of its boundary is known to within that (decision 2821). Edges, not vertices: a vertex's tolerance is a ball about
    // one point. Only the tolerances are measured, and the box only past that growth
    private static Diagnostic? Loose(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        double tolerance = 0;
        for (var edges = new Explorer(result, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (!Tool.Degenerated(edge))
            {
                tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
            }
        }
        double inputs = Math.Max(LargestTolerance(arguments, tools, null), Tolerances.Linear);
        if (!(tolerance > GrownFactor * inputs))
        {
            return null;
        }
        BoundingBox box = result.BoundsOrThrow(optimal: true);
        double size = box.IsEmpty ? 0 : box.Minimum.DistanceTo(box.Maximum);
        if (!(tolerance > LooseOfSize * size))
        {
            return null;
        }
        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
            $"The result's edges' tolerance, {Figure(tolerance)}, grown from its inputs' {Figure(inputs)}, is {Figure(tolerance / size)} of its size, {Figure(size)}: nothing of it can be shown right."));
    }

    // The warning that an input's tolerance is loose beside the smallest input solid (decision 3147): the depth the check's
    // points must lie inside, ten times the tolerance, passes the depth asked of a sound input, a thousandth of the solid's size
    // (IsLoose); null where it isn't, or there is no solid. One gate for every layer, checked or not: the size is the cube
    // root of the smallest solid's box, which needs no volume measured (a box holds more than its solid, so a thin solid's
    // looseness is said a little less). The tolerances are one pass over the inputs
    internal static Diagnostic? LooseInput(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools)
    {
        double tolerance = LargestTolerance(arguments, tools, null);
        if (!(MarginOfTolerance * tolerance > Tolerances.Linear))
        {
            return null;
        }
        double size = SmallestSize(arguments, tools);
        if (!IsLoose(tolerance, size))
        {
            return null;
        }
        return Diagnostic.Warning(BooleanDiagnostics.LooseInput, string.Create(CultureInfo.InvariantCulture,
                $"An input's tolerance, {tolerance:G3}, is loose beside the smallest input solid, whose box is {size:G4} cubed: the result may be wrong anywhere within ten times that tolerance, {MarginOfTolerance * tolerance:G3}, of the inputs' surfaces, and the check of it can't see an error that close."))
            .WithValue("tolerance", tolerance).WithValue("size", size);
    }

    // Whether a tolerance is loose beside a solid of the given size (the cube root of its box): ten times it, the depth the
    // check's points must lie inside, passes a thousandth of the size, the depth asked of a sound input (decision 3147)
    private static bool IsLoose(double tolerance, double size) =>
        double.IsFinite(size) && MarginOfTolerance * tolerance > OverlapDepth * size;

    // The cube root of the smallest box of the inputs' solids; infinite where there is none, or one can't be bounded
    private static double SmallestSize(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools)
    {
        double smallest = double.PositiveInfinity;
        try
        {
            foreach (Shape shape in arguments.Concat(tools))
            {
                foreach (Solid solid in shape.SubShapes<Solid>())
                {
                    if (solid.BoundsOrThrow(optimal: false) is { IsEmpty: false } box)
                    {
                        Vector3D extent = box.Maximum - box.Minimum;
                        smallest = Math.Min(smallest, Math.Abs(extent.X * extent.Y * extent.Z));
                    }
                }
            }
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            // (a solid that can't be bounded: the check says what it can of it)
            return double.PositiveInfinity;
        }
        return Math.Cbrt(smallest);
    }

    // Whether an edge's curve is exact: a line, a circle or a conic
    internal static bool IsExact(Edge edge) =>
        new EdgeCurveAdaptor(edge).GetType() is CurveKind.Line or CurveKind.Circle or CurveKind.Ellipse or CurveKind.Hyperbola or CurveKind.Parabola;

    // The largest tolerance of a shape's exact edges: lines, circles and conics, not degenerate
    internal static double ExactEdgesTolerance(Shape shape)
    {
        double largest = 0;
        for (var edges = new Explorer(shape, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (!Tool.Degenerated(edge) && Tool.Tolerance(edge) > largest
                && new EdgeCurveAdaptor(edge).GetType() is CurveKind.Line or CurveKind.Circle or CurveKind.Ellipse or CurveKind.Hyperbola or CurveKind.Parabola)
            {
                largest = Tool.Tolerance(edge);
            }
        }
        return largest;
    }

    /// <summary>
    /// Whether a result of one object and one tool says one lies inside the other: a cut that left nothing or
    /// almost nothing, a common or a fuse within the margin of one input's volume, as decision 2952's claims are read; and, where
    /// <paramref name="swallowed"/> is more than 0, only where the difference is within that distance over the faces of the input
    /// said to be inside, the most a fuzzy value of it can make of the inputs' difference (decision 2822). False where a volume
    /// couldn't be measured, or for several on a side.
    /// </summary>
    internal static bool ClaimsInside(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double swallowed = 0)
    {
        if (arguments.Count != 1 || tools.Count != 1)
        {
            return false;
        }
        try
        {
            // The volumes the check measured, kept for each solid
            Measure a = new(), b = new(), r = new();
            a.Add(arguments[0]);
            b.Add(tools[0]);
            r.Add(result);
            if (a.Count == 0 || b.Count == 0)
            {
                return false;
            }
            double margin = Math.Max(a.Sum, b.Sum) * MarginOfSize;
            // Within the margin, and within what the distance over the faces of the input said to be inside holds
            bool Near(double difference, Shape inside) =>
                Math.Abs(difference) <= margin && (swallowed <= 0 || Math.Abs(difference) <= swallowed * MeasureOperations.AreaOrNaN(inside, Measured));
            return rule switch
            {
                BooleanKind.Cut => Near(r.Sum, arguments[0]),
                BooleanKind.Intersect => Near(r.Sum - a.Sum, arguments[0]) || Near(r.Sum - b.Sum, tools[0]),
                _ => Near(r.Sum - a.Sum, tools[0]) || Near(r.Sum - b.Sum, arguments[0]),
            };
        }
        catch (UnconfirmedMeasureException)
        {
            return false;
        }
    }

    private static string Name(BooleanKind rule) => rule switch
    {
        BooleanKind.Intersect => "common",
        BooleanKind.Cut => "cut",
        _ => "fuse",
    };

    // What a point of an input's face is asked against (decision 2944): the other input; or, in a cut by several tools, the
    // tools' union (for the object's faces) or the object less the other tools (for a tool's). Inside the union is inside any
    // of them; inside the object less the others is inside it and outside each of them; on any of their boundaries is on
    private sealed class Side
    {
        private readonly Classified? _within;
        private readonly Classified[] _any;
        private readonly Classified[] _without;

        private Side(Classified? within, Classified[] any, Classified[] without) => (_within, _any, _without) = (within, any, without);

        public static Side Of(Classified shape) => new(shape, [], []);

        public static Side Union(Classified[] shapes) => shapes.Length == 1 ? Of(shapes[0]) : new(null, shapes, []);

        public static Side Less(Classified shape, Classified[] others) => new(shape, [], others);

        public bool Intersects(BoundingBox box) => _within is { } within ? box.Intersects(within.Widened) : _any.Any(a => box.Intersects(a.Widened));

        public Containment Quick(in Point3D point)
        {
            if (_within is not { } within)
            {
                bool on = false;
                foreach (Classified a in _any)
                {
                    switch (a.Quick(point))
                    {
                        case Containment.In:
                            return Containment.In;
                        case Containment.On:
                            on = true;
                            break;
                    }
                }
                return on ? Containment.On : Containment.Out;
            }

            Containment state = within.Quick(point);
            if (state == Containment.Out)
            {
                return state;
            }
            foreach (Classified o in _without)
            {
                switch (o.Quick(point))
                {
                    case Containment.In:
                        return Containment.Out;
                    case Containment.On:
                        state = Containment.On;
                        break;
                }
            }
            return state;
        }

        // Further than the depth from the boundary of what it stands for: inside, deep in a member that holds the point (the
        // union), or deep in the object and from each other tool; outside, deep from each member, or deep in a tool that holds it
        public bool Deep(in Point3D point, double depth, bool excusing = false)
        {
            if (_within is not { } within)
            {
                foreach (Classified a in _any)
                {
                    if (a.Quick(point) == Containment.In)
                    {
                        return a.Deep(point, depth, excusing);
                    }
                }
                foreach (Classified a in _any)
                {
                    if (!a.Deep(point, depth, excusing))
                    {
                        return false;
                    }
                }
                return true;
            }

            foreach (Classified o in _without)
            {
                if (o.Quick(point) == Containment.In)
                {
                    return o.Deep(point, depth, excusing);
                }
            }
            if (!within.Deep(point, depth, excusing))
            {
                return false;
            }
            foreach (Classified o in _without)
            {
                if (!o.Deep(point, depth, excusing))
                {
                    return false;
                }
            }
            return true;
        }
    }

    // The proofs this thread has classified in parallel, for the tests
    [ThreadStatic]
    internal static int s_proofsInParallel;

    // The fewest points the proof classifies in parallel: below this a thread's own classifiers cost more than they save
    private const int PointsInParallel = 16;

    // The proof's classifications made in parallel (unit 15AR), where the check's volumes are integrated in parallel, or null
    // to make them one at a time as they're judged. Each point's two answers depend on the point alone: a classifier sets back
    // what one point leaves before the next (SolidExplorer.ForANewPoint, unit 15C2), so any classifier of the shape gives the
    // same. A classifier isn't safe on two threads at once, so each takes a set of its own from a bag, the check's own set
    // first, and puts it back; a set is used by one thread at a time, and the shapes are only read. What a classification
    // throws is kept with its point and thrown when the point is judged, so a point after the proof has decided throws nothing
    private static (Containment Other, Containment Result, Exception? Failed)[]? InParallel(List<(Point3D Point, bool IsArgument, Exception? Failed)> points, List<bool> held, Shared shared,
        bool empty)
    {
        if (!ParallelVolumes.Current || OsdParallel.IsSerial || points.Count < PointsInParallel)
        {
            return null;
        }
        s_proofsInParallel++;
        var sides = new (Containment Other, Containment Result, Exception? Failed)[points.Count];
        var sets = new ConcurrentBag<(Classified Argument, Classified Tool, Classified Result)>([(shared.Argument, shared.Tool, shared.Result)]);
        OsdParallel.For(0, points.Count, k =>
        {
            if (!sets.TryTake(out var set))
            {
                // A set's classifiers share their faces' intersectors, as the check's own do: a set is used by one thread at a time
                var intersectors = new FaceIntersectors();
                set = (new Classified(shared.Argument.Shape, intersectors, shared.Reading), new Classified(shared.Tool.Shape, intersectors, shared.Reading),
                       new Classified(shared.Result.Shape, intersectors, shared.Reading));
            }
            try
            {
                (Point3D point, bool isArgument, Exception? unasked) = points[k];
                if (unasked is not null)
                {
                    return;
                }
                Containment side = (isArgument ? set.Tool : set.Argument).Quick(point);
                sides[k] = (side, side == Containment.On ? Containment.Unknown : held[k] ? Containment.On : empty ? Containment.Out : set.Result.Quick(point), null);
            }
            catch (Exception e)
            {
                shared.Fail();
                sides[k] = (Containment.Unknown, Containment.Unknown, e);
            }
            finally
            {
                sets.Add(set);
            }
        });
        // The workers' own classifiers, not the check's, which it asks again (decision 3023)
        foreach ((Classified argument, Classified tool, Classified result) in sets)
        {
            if (!ReferenceEquals(argument, shared.Argument))
            {
                argument.Destroy();
                tool.Destroy();
                result.Destroy();
            }
        }
        return sides;
    }

    // What ProvedToOverlap's question returns for a point that proves the result may be right
    private static readonly Diagnostic Passed = Diagnostic.Warning(BooleanDiagnostics.Passed, "");

    // Faces or shells against solids have no volume to go by, so their result's faces are looked at (decision 1932): what a common
    // keeps must not be outside the solids, and what a cut keeps must not be inside them. OCCT #1039 keeps 86898 of a slice through a
    // model, with an edge of the section lost, where the slice beside it keeps 70013. A point counts only if it's further from the
    // solids' shells than tolerance could explain, and two are asked for, as a classifier can be wrong about one. The inputs' faces
    // are looked at too, for what the result ought to have kept. A result whose wrong part falls between the points is passed.
    private static Diagnostic? FacesAgainstSolids(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double fuzzyValue,
                                                  Reading reading)
    {
        if (rule == BooleanKind.Fuse)
        {
            return null;
        }

        IReadOnlyList<Shape> solids, others;
        if (AllSolids(tools) && HasSolid(tools) && !HasSolid(arguments))
        {
            (solids, others) = (tools, arguments);
        }
        else if (rule == BooleanKind.Intersect && AllSolids(arguments) && HasSolid(arguments) && !HasSolid(tools))
        {
            (solids, others) = (arguments, tools);
        }
        else
        {
            return null;
        }

        if (others.Any(static o => o.IsDefault) || result.AllFaces().Length > FacesLooked
            || others.Sum(static o => o.AllFaces().Length) is 0 or > FacesLooked || !Trustworthy(solids))
        {
            return null;
        }

        List<SolidClassifier> classifiers = [.. solids.SelectMany(static s => s.AllSolids()).Select(static s => new SolidClassifier(s))];
        using var destroyed = new Destroyed(classifiers);
        double size = Math.Cbrt(solids.Sum(static s => VolumeOf(s)));
        double depth = OverlapDepth * size + MarginOfTolerance * (LargestTolerance(arguments, tools, result) + fuzzyValue);
        int found = 0;
        Point3D first = default;
        foreach (Face face in result.AllFaces().Concat(others.SelectMany(static o => o.AllFaces())))
        {
            bool ofInput = found >= 0 && !result.AllFaces().Contains(face);
            // Its own bounds, from its wires; a face with none, such as an infinite plane, has nothing to sample
            if (face.BoundsOrThrow(optimal: false) is var faceBox && (faceBox.IsEmpty || !(faceBox.Minimum.DistanceTo(faceBox.Maximum) <= UnboundedFace)))
            {
                continue;
            }

            FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
            if (!double.IsFinite(fromU + toU + fromV + toV))
            {
                continue;
            }

            // One classifier of the face for its points, not one each (unit 13A)
            var inFace = new FaceClassifier2D(face, Tolerances.Linear);
            for (int i = 1; i <= FaceGrid; i++)
            {
                for (int j = 1; j <= FaceGrid; j++)
                {
                    double u = fromU + (toU - fromU) * i / (FaceGrid + 1), v = fromV + (toV - fromV) * j / (FaceGrid + 1);
                    if (inFace.Perform(new Point2D(u, v)) != Containment.In)
                    {
                        continue;
                    }

                    Point3D point = surface.Value(u, v);
                    bool inside = classifiers.Any(c => Inside(c, point));
                    bool kept = inside == (rule == BooleanKind.Intersect);
                    // Of the result: it mustn't be what the operation drops. Of the input: what the operation keeps must be in the result
                    if (kept != ofInput || !solids.All(s => Deep(point, s, depth, reading))
                        || (ofInput && !Deep(KeptDistances.Reach.Of(result.Distance(Vertex.VertexAt(point))), depth, reading, excusing: false)))
                    {
                        continue;
                    }

                    if (found++ == 0)
                    {
                        first = point;
                    }

                    if (found >= 2)
                    {
                        string at = LocalFrame.Said(first, Figure);
                        return Diagnostic.Error(DiagnosticCode.InvalidResult, rule == BooleanKind.Intersect
                            ? $"The common's result isn't the part of its faces inside the solid, at the point {at} and others. An intersection was probably lost."
                            : $"The cut's result isn't the part of its faces outside the solid, at the point {at} and others. An intersection was probably lost.");
                    }
                }
            }
        }

        return null;
    }

    // Kerf (decision 87406): the proofs above ask an object of one solid and a tool of one solid, or a cut's several tools, as what
    // several solids mean together isn't plain, and the volume of several proves little: a fuse is only known to be as large as its
    // largest solid. A plate and a ball with a rod through it, all one object, fused with a small ball, gave the plate and the small
    // ball alone, 65065 for 71828, valid and inside every rule. But what a point on one solid's face says needs no other: it is in the
    // union, whatever the others are; it is in the cut if it is the object's and out of each tool; and in the common if a solid of
    // the other side holds it. Two such points well outside the result prove that the result lost a part. And one on a tool's face
    // is never inside a cut, nor one of a common's outside every solid of the other side: two that are prove that it kept a part (a
    // ball and a rod cut from a block at once, the ball sticking out of the rod, left the ball's part of 25 in)
    private static Diagnostic? ProvedOfSeveral(BooleanKind rule, Shared shared, double fuzzyValue)
    {
        (Classified[] objects, Classified[] tools) = shared.Solids();
        if (objects.Length == 1 && tools.Length == 1)
        {
            return null;
        }
        ResultBoundary boundary = shared.Boundary;
        Classified result = shared.Result;
        bool empty = result.Box.IsEmpty;
        int found = 0;
        Point3D first = default;
        foreach ((Classified own, bool isObject) in objects.Select(static o => (o, true)).Concat(tools.Select(static t => (t, false))))
        {
            Classified[] others = isObject ? tools : objects;
            double depth = -1;
            foreach (Face face in own.Shape.AllFaces())
            {
                Cancellation.ThrowIfRequested();
                if (boundary.Has(face)
                    || (face.BoundsOrThrow(optimal: false) is var faceBox && (faceBox.IsEmpty || !(faceBox.Minimum.DistanceTo(faceBox.Maximum) <= UnboundedFace)))
                    || (rule == BooleanKind.Intersect && !others.Any(o => o.Box.Intersects(faceBox))))
                {
                    continue;
                }
                FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
                if (!double.IsFinite(fromU + toU + fromV + toV))
                {
                    continue;
                }
                FaceClassifier2D inFace = shared.FaceClassifiers.Of(face);
                ResultBoundary.Here onIt = boundary.Near(face, surface);
                for (int k = 0; k < InputFaceGrid * InputFaceGrid; k++)
                {
                    double u = fromU + (toU - fromU) * (k / InputFaceGrid + 1) / (InputFaceGrid + 1), v = fromV + (toV - fromV) * (k % InputFaceGrid + 1) / (InputFaceGrid + 1);
                    var uv = new Point2D(u, v);
                    if (inFace.Perform(uv) != Containment.In || onIt.HoldsInFace(uv))
                    {
                        continue;
                    }
                    Point3D point = surface.Value(u, v);
                    if (onIt.HoldsOnPlane(point))
                    {
                        continue;
                    }
                    Containment inResult = empty ? Containment.Out : result.Quick(point);
                    if (inResult is not (Containment.In or Containment.Out) || (inResult == Containment.In && (rule == BooleanKind.Fuse || (rule == BooleanKind.Cut && isObject)))
                        || (inResult == Containment.Out && rule == BooleanKind.Cut && !isObject))
                    {
                        continue;
                    }
                    if (depth < 0)
                    {
                        if (!shared.Trustworthy)
                        {
                            return null;
                        }
                        depth = OverlapDepth * Math.Cbrt(VolumeOf(own.Shape)) + MarginOfTolerance * (shared.LargestTolerance + fuzzyValue);
                    }
                    bool OutOfOthers() => others.All(o => o.Quick(point) == Containment.Out && o.Deep(point, depth));
                    bool wrong = rule switch
                    {
                        BooleanKind.Fuse => true,
                        BooleanKind.Cut => !isObject || OutOfOthers(),
                        _ => inResult == Containment.In ? OutOfOthers() : others.Any(o => o.Quick(point) == Containment.In && o.Deep(point, depth)),
                    };
                    if (!wrong || !(empty || result.Deep(point, depth)))
                    {
                        continue;
                    }
                    if (found++ == 0)
                    {
                        first = point;
                    }
                    if (found >= 2)
                    {
                        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                            $"The {Name(rule)}'s result is wrong: it {(inResult == Containment.In ? "kept" : "lost")} part of an input, as the point {LocalFrame.Said(first, Figure)} and others, on its solids' faces, show."));
                    }
                }
            }
        }
        return null;
    }

    // A fuse no larger than its larger input holds the smaller one inside it, or has lost part of it: OCCT #1643 gives the body alone,
    // with the lip's part outside it gone, which no rule of volume can see (decision 1937). Two points on the smaller input's faces,
    // well outside the result, prove the second; the volume lost can be too small for a grid inside it to reach.
    private static Diagnostic? ProvedLost(Shared shared, double fuzzyValue, double smallerVolume)
    {
        if (!shared.OneEach || smallerVolume <= 0)
        {
            return null;
        }

        Shape result = shared.Result.Shape;
        bool argumentIsSmaller = VolumeOf(shared.Argument.Shape) <= VolumeOf(shared.Tool.Shape);
        Classified larger = argumentIsSmaller ? shared.Tool : shared.Argument;
        Shape smaller = argumentIsSmaller ? shared.Argument.Shape : shared.Tool.Shape;
        if (smaller.AllFaces().Length > FacesLooked)
        {
            return null;
        }

        // A point can prove something only if it's well outside the result, so a point on the result's boundary is passed over
        // before it's classified (unit 13A; ResultBoundary). A small part fused onto a large one keeps most of its faces, or pieces
        // of them, or lies on the large one's, and they were most of what this classified: a bump of 1.5 by 0.5 on a door 1,688
        // classifications and distances, 311 MB, after a Boolean of 8 MB
        ResultBoundary boundary = shared.Boundary;

        // The classifiers are made when a point needs them: a classifier's first point fills its trees, about 3 ms on the door,
        // and a boss inside the door never asks the door's
        Classified inResult = shared.Result;
        double depth = -1;
        int found = 0;
        Point3D first = default;
        foreach (Face face in smaller.AllFaces())
        {
            // Its own bounds, from its wires; a face with none, such as an infinite plane, has nothing to sample
            if (boundary.Has(face)
                || (face.BoundsOrThrow(optimal: false) is var faceBox && (faceBox.IsEmpty || !(faceBox.Minimum.DistanceTo(faceBox.Maximum) <= UnboundedFace))))
            {
                continue;
            }

            FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
            if (!double.IsFinite(fromU + toU + fromV + toV))
            {
                continue;
            }

            FaceClassifier2D inFace = shared.FaceClassifiers.Of(face);
            ResultBoundary.Here onIt = boundary.Near(face, surface);
            for (int i = 1; i <= FaceGrid; i++)
            {
                for (int j = 1; j <= FaceGrid; j++)
                {
                    double u = fromU + (toU - fromU) * i / (FaceGrid + 1), v = fromV + (toV - fromV) * j / (FaceGrid + 1);
                    var uv = new Point2D(u, v);
                    if (inFace.Perform(uv) != Containment.In || onIt.HoldsInFace(uv))
                    {
                        continue;
                    }

                    Point3D point = surface.Value(u, v);
                    if (onIt.HoldsOnPlane(point))
                    {
                        continue;
                    }
                    // What's inside the larger input is in a fuse whatever its classifier says of the result; and a point on the
                    // boundary of either is within its tolerance of it, so can't be deep outside it
                    if (inResult.StateOf(point) is Containment.In or Containment.On || larger.StateOf(point) is Containment.In or Containment.On)
                    {
                        continue;
                    }

                    if (depth < 0)
                    {
                        if (!shared.Trustworthy)
                        {
                            return null;
                        }
                        depth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * (shared.LargestTolerance + fuzzyValue);
                    }

                    if (Deep(point, result, depth, shared.Reading) && Deep(point, larger.Shape, depth, shared.Reading))
                    {
                        if (found++ == 0)
                        {
                            first = point;
                        }
                        if (found >= 2)
                        {
                            return Diagnostic.Error(DiagnosticCode.InvalidResult,
                                $"The fuse's result is wrong: it lost part of an input, as the point {LocalFrame.Said(first, Figure)} and others are on that input and outside the result.");
                        }
                    }
                }
            }
        }
        return null;
    }

    // Within the rules of volume, a result can still have lost a part, as a fuse of crossing cylinders lost their common part, 16.5%
    // of it, valid. So where the result's tolerances say surfaces nearly touched, which is where this happens, points through the
    // inputs' box are asked what the operation says of them, and two that disagree, deep in or out of all three, prove it wrong
    // (decision 1924). A point outside a shape's box is outside it, and further from it than its distance to the box, so neither
    // needs a classifier; and of the inputs only what decides the operation's answer is asked (unit 13K)
    // Kerf (decision 3148): asked of a result of loose inputs past a rule (plainDepth), whatever the result's tolerance, at a
    // sound input's depth, the tolerance left out, and only the grid
    private static Diagnostic? ProvedByPoints(BooleanKind rule, Shared shared, double fuzzyValue, double smallerVolume, bool plainDepth = false)
    {
        if (!shared.OneEach || (!plainDepth && shared.ResultTolerance <= NearlyTouching) || shared.Result.Shape.AllFaces().Length > MostFacesAsked
            || shared.Argument.Shape.AllFaces().Length > MostFacesAsked || shared.Tool.Shape.AllFaces().Length > MostFacesAsked)
        {
            return null;
        }

        s_pointChecks++;
        BoundingBox inA = shared.Argument.Box, inB = shared.Tool.Box;
        if (inA.IsEmpty || inB.IsEmpty)
        {
            return null;
        }
        BoundingBox all = inA.Union(inB);
        Point3D from = all.Minimum, to = all.Maximum;
        if (!double.IsFinite(from.X + from.Y + from.Z + to.X + to.Y + to.Z))
        {
            return null;
        }

        double depth = -1;
        int found = 0;
        Point3D first = default;
        bool should = false;
        for (int i = 1; i <= PointsGrid; i++)
        {
            for (int j = 1; j <= PointsGrid; j++)
            {
                for (int k = 1; k <= PointsGrid; k++)
                {
                    var point = new Point3D(from.X + (to.X - from.X) * i / (PointsGrid + 1), from.Y + (to.Y - from.Y) * j / (PointsGrid + 1),
                                            from.Z + (to.Z - from.Z) * k / (PointsGrid + 1));
                    // Only what the answer needs: a common's point outside the object is outside it whatever the tool says
                    // The tool is asked only where the answer needs it: null until then, never a state
                    Containment inArgument = shared.Argument.Quick(point);
                    Containment? inTool = null;
                    should = rule switch
                    {
                        BooleanKind.Intersect => inArgument == Containment.In && (inTool = shared.Tool.Quick(point)) == Containment.In,
                        BooleanKind.Cut => inArgument == Containment.In && (inTool = shared.Tool.Quick(point)) != Containment.In,
                        _ => inArgument == Containment.In || (inTool = shared.Tool.Quick(point)) == Containment.In,
                    };
                    Containment inResult = shared.Result.Quick(point);
                    if (should == (inResult == Containment.In))
                    {
                        continue;
                    }

                    // A point on the boundary of any of the three is within its tolerance of it, so can't be deep
                    inTool ??= shared.Tool.Quick(point);
                    if (inArgument == Containment.On || inTool == Containment.On || inResult == Containment.On)
                    {
                        continue;
                    }
                    if (depth < 0)
                    {
                        if (!shared.Trustworthy)
                        {
                            return null;
                        }
                        depth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * ((plainDepth ? 0 : shared.LargestTolerance) + fuzzyValue);
                    }
                    if (shared.Argument.Deep(point, depth) && shared.Tool.Deep(point, depth) && shared.Result.Deep(point, depth) && found++ == 0)
                    {
                        first = point;
                    }
                    if (found >= 2)
                    {
                        string name = rule switch
                        {
                            BooleanKind.Intersect => "common",
                            BooleanKind.Cut => "cut",
                            _ => "fuse",
                        };
                        string at = LocalFrame.Said(first, Figure);
                        return Diagnostic.Error(DiagnosticCode.InvalidResult, should
                            ? $"The {name}'s result is wrong: the point {at} and others should be in it and aren't."
                            : $"The {name}'s result is wrong: the point {at} and others shouldn't be in it and are.");
                    }
                }
            }
        }
        return plainDepth ? null : (rule == BooleanKind.Fuse ? null : ProvedOffBoundary(rule, shared, fuzzyValue, smallerVolume)) ?? ProvedOpen(rule, shared);
    }

    // A result's faces must close: the volume they bound is then the same about any point. Where an edge's curve on a face is off
    // its curve in space, as R = 5000's common's starts 1.73 from its vertex, which the edge's tolerance of 1.732 covers, the face's
    // boundary in its parameters is open there, and the volume, which is integrated from it, misses what the gap leaves out: 1.4e-4
    // of the common, valid and inside every rule (unit 15AH). Every point is within the tolerance of right, so no point can show it.
    // Each face's part of the volume is integrated about two corners of the result's box; closed faces give the same sum to the
    // integration's 1e-6 of each part, and faces that don't, sums apart by what the gap misses times the corners' distance
    private static Diagnostic? ProvedOpen(BooleanKind rule, Shared shared)
    {
        BoundingBox box = shared.Result.Box;
        if (shared.Doubted || box.IsEmpty || !shared.Trustworthy)
        {
            return null;
        }
        Point3D low = box.Minimum, high = box.Maximum;
        (double aboutLow, double aboutHigh, double parts) = VolumesAbout(shared.Result.Shape, low, high, shared.Work);
        if (!double.IsFinite(aboutLow + aboutHigh + parts) || !(Math.Abs(aboutLow - aboutHigh) > OpenFaces * parts))
        {
            return null;
        }

        // A result can't close better than the faces it was cut from: an input whose own faces don't close, as bug227's with a
        // vertex of tolerance 0.6, passes its gap on, which isn't the Boolean's. So only what's open past the inputs' gaps, taken
        // about the same two points, counts
        double inherited = 0;
        foreach (Shape input in new[] { shared.Argument.Shape, shared.Tool.Shape })
        {
            (double inputLow, double inputHigh, _) = VolumesAbout(input, low, high, shared.Work);
            inherited += Math.Abs(inputLow - inputHigh);
        }
        if (!(Math.Abs(aboutLow - aboutHigh) - inherited > OpenFaces * parts))
        {
            return null;
        }
        string name = rule switch
        {
            BooleanKind.Intersect => "common",
            BooleanKind.Cut => "cut",
            _ => "fuse",
        };
        // A failure, not a warning (the owner, 14 November 2026): a Boolean of two closed solids that gives faces which don't close
        // has made something other than a solid, whatever its points say
        return Diagnostic.Error(DiagnosticCode.InvalidResult,
            $"The {name}'s result is wrong: its faces don't close, as the volume they bound is {Figure(aboutLow)} taken about one corner of its box and {Figure(aboutHigh)} about the other, so an edge's curve on a face is off its curve in space.");
    }

    // Decision 1937's proof for a common and a cut (unit 15AH): a common's boundary is each input's faces where they're inside the
    // other, and a cut's is the object's faces outside the tool and the tool's inside the object. So a point on such a face, deep
    // on its side of the other input and deep off the result, proves the result wrong; two are asked for, as a classifier can be
    // wrong about one. A point already on the result's boundary is passed over first, as the fuse's proof does (unit 13A), and
    // each shape's box answers before its classifier (unit 13K). Asked where decision 1924's points are, with what they keep
    private static Diagnostic? ProvedOffBoundary(BooleanKind rule, Shared shared, double fuzzyValue, double smallerVolume)
    {
        // Far from the origin for their size, the classifiers and distances can't be trusted at a face: bug29843_2's cut, a part of
        // 3,000 placed 6e8 away, had points of its object's faces 20 outside the tool and 21 to 58 from the result, and the same
        // shapes moved to the origin pass, as the cut is right (its volume and area are OCCT's)
        BoundingBox both = shared.Argument.Box.Union(shared.Tool.Box);
        if (both.IsEmpty || !(Math.Max(both.Minimum.DistanceTo(Point3D.Origin), both.Maximum.DistanceTo(Point3D.Origin)) <= FarFromOrigin * both.Minimum.DistanceTo(both.Maximum)))
        {
            return null;
        }

        ResultBoundary boundary = shared.Boundary;
        Classified result = shared.Result;
        double depth = -1;
        int found = 0;
        Point3D first = default;
        bool firstOnTool = false;
        foreach ((Classified own, Classified other, bool inside) in new[] { (shared.Argument, shared.Tool, rule == BooleanKind.Intersect), (shared.Tool, shared.Argument, true) })
        {
            bool onTool = ReferenceEquals(own, shared.Tool);
            BoundingBox otherBox = other.Box;
            foreach (Face face in own.Shape.AllFaces())
            {
                // Its own bounds, from its wires; a face with none, such as an infinite plane, has nothing to sample. A face
                // wholly outside the other's box has no point inside it
                if (boundary.Has(face)
                    || (face.BoundsOrThrow(optimal: false) is var faceBox && (faceBox.IsEmpty || !(faceBox.Minimum.DistanceTo(faceBox.Maximum) <= UnboundedFace)
                                                              || (inside && !faceBox.Intersects(otherBox)))))
                {
                    continue;
                }

                FaceSurfaceAdaptor surface = Bounded(face, out double fromU, out double toU, out double fromV, out double toV);
                if (!double.IsFinite(fromU + toU + fromV + toV))
                {
                    continue;
                }

                FaceClassifier2D inFace = shared.FaceClassifiers.Of(face);
                ResultBoundary.Here onIt = boundary.Near(face, surface);
                for (int i = 1; i <= OffBoundaryGrid; i++)
                {
                    for (int j = 1; j <= OffBoundaryGrid; j++)
                    {
                        double u = fromU + (toU - fromU) * i / (OffBoundaryGrid + 1), v = fromV + (toV - fromV) * j / (OffBoundaryGrid + 1);
                        var uv = new Point2D(u, v);
                        if (inFace.Perform(uv) != Containment.In || onIt.HoldsInFace(uv))
                        {
                            continue;
                        }

                        Point3D point = surface.Value(u, v);
                        // On the boundary only on the side asked of the other input; a point on the other's boundary, or on the
                        // result's, is within a tolerance of it, so can't be deep
                        if (onIt.HoldsOnPlane(point) || other.Quick(point) != (inside ? Containment.In : Containment.Out)
                            || result.Quick(point) == Containment.On)
                        {
                            continue;
                        }
                        // And on its own input as its classifier sees it, or the point proves nothing
                        if (own.Quick(point) != Containment.On)
                        {
                            continue;
                        }

                        if (depth < 0)
                        {
                            if (!shared.Trustworthy)
                            {
                                return null;
                            }
                            depth = OverlapDepth * Math.Cbrt(smallerVolume) + MarginOfTolerance * (shared.LargestTolerance + fuzzyValue);
                        }
                        if (!result.Deep(point, depth) || !other.Deep(point, depth))
                        {
                            continue;
                        }

                        if (found++ == 0)
                        {
                            (first, firstOnTool) = (point, onTool);
                        }
                        if (found >= 2)
                        {
                            string at = LocalFrame.Said(first, Figure);
                            return Diagnostic.Error(DiagnosticCode.InvalidResult, rule == BooleanKind.Intersect
                                ? $"The common's result is wrong: the point {at} and others, on an input's face inside the other input, aren't on its boundary."
                                : firstOnTool
                                    ? $"The cut's result is wrong: the point {at} and others, on the tool's face inside the object, aren't on its boundary."
                                    : $"The cut's result is wrong: the point {at} and others, on the object's face outside the tool, aren't on its boundary.");
                        }
                    }
                }
            }
        }
        return null;
    }

    // What's surely on a result's boundary, without classifying in 3D (unit 13A): a face of an input that's one of the result's
    // lies on it all over, a point inside a face of the result on the same surface, placed the same, is on it too, as is one within
    // a tolerance of a plane of the result and inside its face. Made when a check first asks it, and kept for the check's questions
    internal sealed class ResultBoundary
    {
        private readonly HashSet<Shape> _faces = new(ShapeHasher.Instance);
        private readonly Dictionary<Surface, List<(Placement Placement, InFace Classifier)>> _onSurface = new(ReferenceEqualityComparer.Instance);
        private readonly List<ResultPlane> _planes = [];

        // Kerf (decision 2703): the planes' numbers in _planes by the cell their normal falls in, made when a planar face
        // first asks; see Parallel
        private Dictionary<(long X, long Y, long Z), List<int>>? _byNormal;

        // The side of a cell of normals. Near keeps the planes whose normal is parallel to the face's, by
        // Direction3D.IsParallel(normal, 1e-9): the angle between the two unit normals, or its supplement, at most 1e-9. Two
        // unit vectors an angle t apart are 2 sin(t / 2) <= t apart, so each coordinate differs by at most t (from the reverse
        // normal, for the supplement). AngleTo takes the angle as the asin of the cross product's length wherever the dot
        // product is past 0.707 either way, so near 0 and pi it is right to rounding (~1e-16), and elsewhere it is past pi / 4,
        // nowhere near 1e-9. Directions are kept unit vectors. So a plane Near keeps has each coordinate of its normal within
        // about 1e-9 of the face's normal or of its reverse, and the face's cell of 1e-6 and its 26 neighbours, both ways,
        // hold it, with a margin of a thousand times. A coordinate on a cell's edge, or an axis's 0 or -0 (floor gives -0 and
        // 0 the same cell), is in one cell, and the neighbours either side of it are looked in
        private const double NormalCell = 1e-6;

        /// <summary>For the tests (decision 2703): on this thread, Near scans every plane, as before the cells.</summary>
        [ThreadStatic]
        internal static bool s_scanAllPlanes;

        public ResultBoundary(Shape result, FaceClassifiers? classifiers = null)
        {
            foreach (Face face in result.AllFaces())
            {
                _faces.Add(face);
                if (Tool.Surface(face, out Placement placement) is { } surface)
                {
                    if (!_onSurface.TryGetValue(surface, out var faces))
                    {
                        _onSurface[surface] = faces = [];
                    }
                    var classifier = new InFace(face, classifiers);
                    faces.Add((placement, classifier));
                    // The plane in place, from an adaptor without the face's bounds, which a plane doesn't depend on and which cost a
                    // pass over its edges' curves on its parameters for each planar face of the result and of both inputs (unit 15AR)
                    if (surface is PlaneSurface plane)
                    {
                        _planes.Add(new ResultPlane(new FaceSurfaceAdaptor(face, false).Plane(), plane.Plane, placement, classifier, Math.Max(Tool.Tolerance(face), Tolerances.Linear)));
                    }
                }
            }
        }

        // The face is one of the result's, so on its boundary all over
        public bool Has(Face face) => _faces.Contains(face);

        // The result's faces that can hold a point of this face of an input without a classification in 3D
        public Here Near(Face face, FaceSurfaceAdaptor surface)
        {
            List<(Placement Placement, InFace Classifier)> faces = [];
            List<ResultPlane>? planes = null;
            if (Tool.Surface(face, out Placement here) is { } own)
            {
                if (_onSurface.TryGetValue(own, out var sharing))
                {
                    faces.AddRange(sharing.Where(s => s.Placement.IsEqual(here)));
                }
                if (own is PlaneSurface)
                {
                    Direction3D normal = surface.Plane().Axis.Direction;
                    if (s_scanAllPlanes)
                    {
                        planes = [.. _planes.Where(p => p.World.Axis.Direction.IsParallel(normal, 1e-9))];
                    }
                    else
                    {
                        planes = ParallelTo(normal);
                    }
                }
            }
            return new Here(faces, planes ?? []);
        }

        // Kerf (lane PRF3, decision 3567): the planes Parallel finds for a normal, found once for each normal and given
        // again to every face with the same one, bit for bit: what Parallel finds depends on the normal and the planes
        // alone, and the planes are fixed once made. A perforated plate's 330 faces have a handful of normals between them,
        // and each face found its many parallel planes afresh, on every cut. The list is shared, so Here only reads it
        private Dictionary<(long X, long Y, long Z), List<ResultPlane>>? _parallelTo;

        private List<ResultPlane> ParallelTo(in Direction3D normal)
        {
            (long, long, long) key = (BitConverter.DoubleToInt64Bits(normal.X), BitConverter.DoubleToInt64Bits(normal.Y), BitConverter.DoubleToInt64Bits(normal.Z));
            _parallelTo ??= [];
            if (!_parallelTo.TryGetValue(key, out List<ResultPlane>? found))
            {
                found = [];
                Parallel(normal, found);
                _parallelTo[key] = found;
            }
            return found;
        }

        // Kerf (decision 2703): the planes whose normal IsParallel to `normal` within 1e-9, in _planes' order: what the scan
        // of every plane keeps, from the cells that can hold them (NormalCell says why they can). Each input face scanned
        // every plane of the result, which on a mesh of 100,000 faces was 5e9 tests and most of a checked Boolean's time
        private void Parallel(in Direction3D normal, List<ResultPlane> into)
        {
            if (_byNormal is null)
            {
                _byNormal = [];
                for (int k = 0; k < _planes.Count; k++)
                {
                    (long X, long Y, long Z) cell = Cell(_planes[k].World.Axis.Direction.X, _planes[k].World.Axis.Direction.Y, _planes[k].World.Axis.Direction.Z);
                    if (!_byNormal.TryGetValue(cell, out List<int>? inCell))
                    {
                        _byNormal[cell] = inCell = [];
                    }
                    inCell.Add(k);
                }
            }

            var found = new List<int>();
            foreach (double sign in new[] { 1.0, -1.0 })
            {
                (long x, long y, long z) = Cell(sign * normal.X, sign * normal.Y, sign * normal.Z);
                for (long dx = -1; dx <= 1; dx++)
                {
                    for (long dy = -1; dy <= 1; dy++)
                    {
                        for (long dz = -1; dz <= 1; dz++)
                        {
                            if (_byNormal.TryGetValue((x + dx, y + dy, z + dz), out List<int>? inCell))
                            {
                                found.AddRange(inCell);
                            }
                        }
                    }
                }
            }

            // In the planes' own order, each once (a cell can't be both ways' for a unit normal, but nothing hangs on that)
            found.Sort();
            int last = -1;
            foreach (int k in found)
            {
                if (k != last && _planes[k].World.Axis.Direction.IsParallel(normal, 1e-9))
                {
                    into.Add(_planes[k]);
                }
                last = k;
            }
        }

        private static (long, long, long) Cell(double x, double y, double z) =>
            ((long)Math.Floor(x / NormalCell), (long)Math.Floor(y / NormalCell), (long)Math.Floor(z / NormalCell));

        public readonly struct Here(List<(Placement Placement, InFace Classifier)> faces, List<ResultPlane> planes)
        {
            /// <summary>For the tests: the result's planes this face's points are asked against, in order.</summary>
            internal IReadOnlyList<ResultPlane> Planes => planes;

            // A point of the input's face, by its parameters, inside a face of the result on the same surface
            public bool HoldsInFace(in Point2D uv)
            {
                foreach ((Placement _, InFace classifier) in faces)
                {
                    if (classifier.Holds(uv))
                    {
                        return true;
                    }
                }
                return false;
            }

            // A point of the input's planar face within a tolerance of a parallel plane of the result, inside its face
            public bool HoldsOnPlane(in Point3D point)
            {
                foreach (ResultPlane plane in planes)
                {
                    if (plane.Holds(point))
                    {
                        return true;
                    }
                }
                return false;
            }
        }
    }

    // The volume a shape's faces bound about two points, and the sum of the faces' parts about both, each face integrated to the
    // precision of Measured. The integrand about the second point differs from the first's only by the point, so its integration
    // asks for the face's surface at the same parameters in the same order wherever its steps fall where the first's did: the
    // first's evaluations are recorded and given back to the second where it asks for the same parameters, which is the same
    // bits as evaluating them again, at about half the evaluations (decision 3021). A frozen face an earlier check of the operation
    // integrated about the same two points is read back from its work (decision 89214)
    internal static (double AboutLow, double AboutHigh, double Parts) VolumesAbout(Shape shape, in Point3D low, in Point3D high, CheckWork? work = null)
    {
        using InexactFits.Scope fits = InexactFits.Watch();
        using BoxFallbacks.Scope boxes = BoxFallbacks.Watch();
        var made = new List<(Face, double, double)>();
        double aboutLow = 0, aboutHigh = 0, parts = 0;
        NormalTape tape = NormalTape.Rent();
        try
        {
            foreach (Face face in shape.AllFaces())
            {
                double fromLow, fromHigh;
                bool keepable = work is not null && CheckWork.Keepable(face);
                if (keepable && work!.Contribution(face, low, high) is { } read)
                {
                    (fromLow, fromHigh) = read;
                }
                else
                {
                    tape.Clear();
                    fromLow = MassPropertiesBuilder.VolumeAbout(face, low, Measured.Tolerance, tape);
                    tape.Replay();
                    fromHigh = MassPropertiesBuilder.VolumeAbout(face, high, Measured.Tolerance, tape);
                    if (keepable)
                    {
                        made.Add((face, fromLow, fromHigh));
                    }
                }
                aboutLow += fromLow;
                aboutHigh += fromHigh;
                parts += Math.Abs(fromLow) + Math.Abs(fromHigh);
            }
        }
        finally
        {
            NormalTape.Return(tape);
        }
        // One that warned on the way is integrated, and warns, each time
        if (made.Count > 0 && fits.Recorded.Count == 0 && boxes.Recorded.Count == 0)
        {
            work!.KeepContributions(made, low, high);
        }
        return (aboutLow, aboutHigh, parts);
    }

    // A planar face of a result: a point within its tolerance of the plane, and inside the face, is on the result's boundary
    internal sealed record ResultPlane(Plane3D World, Plane3D Own, Placement Placement, InFace Classifier, double Tolerance)
    {
        public bool Holds(in Point3D point)
        {
            if (World.DistanceTo(point) > Tolerance)
            {
                return false;
            }
            Engine.Geometry.ElSLib.Parameters(Own, point.Transformed(Placement.Transform.Inverted()), out double u, out double v);
            return Classifier.Holds(new Point2D(u, v));
        }
    }

    // A face's surface over its bounds, and the bounds, which the adaptor has just worked out from the face's edges as
    // BrepTools.UVBounds does: the same figures without a second pass over the curves on its parameters (unit 15AR). A face
    // without a surface has none in its adaptor, so it's asked the usual way
    internal static FaceSurfaceAdaptor Bounded(Face face, out double fromU, out double toU, out double fromV, out double toV)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GeomSurfaceOriginal() is null)
        {
            BrepTools.UVBounds(face, out fromU, out toU, out fromV, out toV);
        }
        else
        {
            (fromU, toU, fromV, toV) = (surface.FirstUParameter(), surface.LastUParameter(), surface.FirstVParameter(), surface.LastVParameter());
        }
        return surface;
    }

    // A face's 2D classifier, made when a point first asks it: most of a result's faces are never asked, and making one for
    // each of the door's 52 was about 2.5 ms
    internal sealed class InFace(Face face, FaceClassifiers? classifiers)
    {
        private FaceClassifier2D? _classifier;

        public bool Holds(in Point2D uv) =>
            (_classifier ??= classifiers?.Of(face) ?? new FaceClassifier2D(face, Tolerances.Linear)).Perform(uv) == Containment.In;
    }

    // Kerf (decision 3029): a 2D classifier for each face the check asks points of, made when a point first asks it and given
    // to every proof after: an input's face is asked by several proofs, and as the boundary of the other input, and a result
    // keeps many of its inputs' faces. A classifier is built from its face (TShape, placement, orientation: the key) and the
    // tolerance alone, and what one point leaves in it is set afresh by the next (FaceClassifier2D: its polygons are read only,
    // its face explorer's probing restarts on every point and its bounds are the face's), so each point gets what a new one
    // would. Held by the check and dropped with it, nothing kept after (the owner's ruling for the bottle lane). One thread's:
    // the check asks its 2D classifiers on its own thread, and another thread asking is given a new one of its own, unshared,
    // which answers as the shared one would
    // Kerf (decision 3124): inside an operation's scope (BooleanChecks) a check is given the operation's work, and
    // a face's classifier an earlier check of the operation handed on is taken from it before one is made; those that may be
    // handed on go back to it when the check ends cleanly
    internal sealed class FaceClassifiers(CheckWork? work = null)
    {
        private readonly Dictionary<Shape, FaceClassifier2D> _byFace = new(EqualityComparer<Shape>.Default);
        private readonly int _thread = Environment.CurrentManagedThreadId;

        // Of those, the ones that may be handed on: taken from the operation's work, or made for a frozen face
        private Dictionary<Shape, FaceClassifier2D>? _keepable;

        // The classifiers taken from an operation's work on this thread, for the tests
        [ThreadStatic]
        internal static int s_taken;

        public Dictionary<Shape, FaceClassifier2D> Keepable => _keepable ?? new(EqualityComparer<Shape>.Default);

        // The classifiers made, and those given again, on this thread, for the tests
        [ThreadStatic]
        internal static int s_made;

        [ThreadStatic]
        internal static int s_shared;

        public FaceClassifier2D Of(in Face face)
        {
            if (Environment.CurrentManagedThreadId != _thread)
            {
                return new FaceClassifier2D(face, Tolerances.Linear);
            }
            if (_byFace.TryGetValue(face, out FaceClassifier2D? kept))
            {
                s_shared++;
                return kept;
            }
            FaceClassifier2D made;
            if (work?.Take2D(face) is { } taken)
            {
                s_taken++;
                made = taken;
            }
            else
            {
                s_made++;
                made = new FaceClassifier2D(face, Tolerances.Linear);
                if (work is null || !CheckWork.Keepable(face))
                {
                    _byFace[face] = made;
                    return made;
                }
            }
            _byFace[face] = made;
            (_keepable ??= new(EqualityComparer<Shape>.Default))[face] = made;
            return made;
        }
    }

    // What one check has learnt of its shapes, each part made when a question first needs it and kept for the questions after
    // (unit 13K): a classifier fills its trees on its first point, about 3 ms on the door, and validating an input is a check of
    // the whole shape, so a check asking several questions of one input and one tool makes each once. One check's, on its thread
    private sealed class Shared(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, bool remade, CheckWork? work) : IDisposable
    {
        // The classifiers made, destroyed when the check is done with them: their explorers give back the nodes of the extrema
        // they kept at once, rather than when collected, so the next check's have the room (review 2 of lane P10, R2-3)
        public void Dispose()
        {
            _argument?.Destroy();
            _tool?.Destroy();
            _result?.Destroy();
            foreach (Classified tool in _tools?.Skip(1) ?? [])
            {
                tool.Destroy();
            }
            foreach (Classified solid in _solids is { } solids ? solids.Objects.Concat(solids.Tools) : [])
            {
                solid.Destroy();
            }
            // Kerf (decision 3124): what it built for its faces, to the operation's next check, where the check ran
            // to its end, no classification failed, nothing was reported to the scopes an operation warns from meanwhile, and
            // the settings are still those the work was made under
            if (_work is { } work && _done && !_failed && !_intersectors.Failed && ScopeReports.Count == _reports && work.Fits())
            {
                work.Keep(_intersectors.Keepable, FaceClassifiers.Keepable);
            }
        }

        // Kerf (decision 3124): the work of the operation the check is made in (BooleanChecks), where it fits; the
        // reports made before the check; whether the check ran to its end, and whether a classification failed in it
        private readonly CheckWork? _work = work;

        /// <summary>The operation's work, for this check to read and add to; null for none.</summary>
        public CheckWork? Work => _work;

        private readonly long _reports = ScopeReports.Count;
        private bool _done, _failed;

        // The check ran to its end: what it built may be handed on
        public void Done() => _done = true;

        // A classification failed, and what it made on the way may be part made: nothing is handed on
        public void Fail() => _failed = true;

        private Classified? _argument, _tool, _result;
        private ResultBoundary? _boundary;
        private double _resultTolerance = -1, _largestTolerance = -1, _inputTolerance = -1;
        private bool? _trustworthy;

        // What the point questions are asked of: one object and one tool, as what several mean together isn't plain
        public bool OneEach => arguments.Count == 1 && tools.Count == 1;

        // An unchecked result, asked only what a crossing left out would show (CheckDoubted)
        public bool Doubted { get; init; }

        // One object, for a cut of it by several tools (decision 2944)
        public bool OneArgument => arguments.Count == 1;

        private Classified[]? _tools;

        // Each tool's classifier, the first the one Tool asks
        public Classified[] ToolsClassified => _tools ??= [Tool, .. tools.Skip(1).Select(t => new Classified(t, _intersectors, Reading))];

        // Each side's solids, one by one, classified each by itself
        public (Classified[] Objects, Classified[] Tools) Solids()
        {
            if (_solids is not { } solids)
            {
                Classified[] Of(IReadOnlyList<Shape> shapes) =>
                    [.. shapes.SelectMany(static s => s.AllSolids()).Select(s => new Classified(s.AsShape(), _intersectors, Reading))];
                _solids = solids = (Of(arguments), Of(tools));
            }
            return solids;
        }

        private (Classified[] Objects, Classified[] Tools)? _solids;

        public Classified Argument => _argument ??= new Classified(arguments[0], _intersectors, Reading);

        public Classified Tool => _tool ??= new Classified(tools[0], _intersectors, Reading);

        public Classified Result => _result ??= new Classified(result, _intersectors, Reading);

        // How its distances are read (decision 3030)
        public Reading Reading { get; } = new();

        public ResultBoundary Boundary => _boundary ??= new ResultBoundary(result, FaceClassifiers);

        // Kerf (decisions 3028 and 3029): the faces' intersectors its classifiers share, and its faces' 2D classifiers, made
        // as they're asked and dropped with the check
        private readonly FaceIntersectors _intersectors = new(work);

        public FaceClassifiers FaceClassifiers { get; } = new(work);

        // The result's own largest tolerance: what a point must be clear of to be judged against it, and, where its inputs don't
        // explain it, what makes the check refuse as unable to tell (decisions 1924, 2822)
        public double ResultTolerance => _resultTolerance >= 0 ? _resultTolerance : _resultTolerance = new ShapeToleranceAnalysis().Tolerance(result, 1);

        // The inputs' largest tolerance, without the result's
        public double InputTolerance => _inputTolerance >= 0 ? _inputTolerance : _inputTolerance = BooleanVolumes.LargestTolerance(arguments, tools, null);

        // The inputs' tolerance at a point: their faces' largest, and an edge's or vertex's larger one only near it, within the
        // margin of that tolerance. A vertex's tolerance is a ball about it, an edge's a tube: a tool of a sphere fused with a
        // cap, made with its spheres turned, had one vertex at 5.1e-4 and its faces at 1e-7, and a cut of a sphere by it to
        // nothing passed, every point of the crescent within ten times the vertex's tolerance of nothing but the faces (review 2
        // of lane U5; decision 2822)
        public double ToleranceAt(in Point3D point)
        {
            if (_raised is null)
            {
                double faces = 0;
                var raised = new List<(Shape Shape, double Tolerance, BoundingBox Near)>();
                foreach (Shape input in arguments.Concat(tools))
                {
                    for (var explorer = new Explorer(input, ShapeKind.Face); explorer.More(); explorer.Next())
                    {
                        faces = Math.Max(faces, Engine.Topology.Brep.Tool.Tolerance(ShapeCasts.Face(explorer.Current())));
                    }
                }
                foreach (Shape input in arguments.Concat(tools))
                {
                    for (var explorer = new Explorer(input, ShapeKind.Edge); explorer.More(); explorer.Next())
                    {
                        double tolerance = Engine.Topology.Brep.Tool.Tolerance(ShapeCasts.Edge(explorer.Current()));
                        if (tolerance > faces)
                        {
                            raised.Add((explorer.Current(), tolerance, explorer.Current().BoundsOrThrow(optimal: false).Enlarged(MarginOfTolerance * tolerance)));
                        }
                    }
                    for (var explorer = new Explorer(input, ShapeKind.Vertex); explorer.More(); explorer.Next())
                    {
                        Vertex vertex = ShapeCasts.Vertex(explorer.Current());
                        double tolerance = Engine.Topology.Brep.Tool.Tolerance(vertex);
                        if (tolerance > faces)
                        {
                            Point3D at = Engine.Topology.Brep.Tool.Pnt(vertex);
                            raised.Add((explorer.Current(), tolerance, new BoundingBox(at, at).Enlarged(MarginOfTolerance * tolerance)));
                        }
                    }
                }
                _facesTolerance = faces;
                _raised = raised;
            }
            double largest = _facesTolerance;
            foreach ((Shape shape, double tolerance, BoundingBox near) in _raised)
            {
                if (tolerance > largest && near.Contains(point)
                    && (shape.Type == ShapeKind.Vertex || Near(KeptDistances.Reach.Of(shape.Distance(Vertex.VertexAt(point))), MarginOfTolerance * tolerance)))
                {
                    largest = tolerance;
                }
            }
            return largest;
        }

        // Within the margin of an edge, so under its tolerance: the larger tolerance excuses, so where only the least the distance
        // is proved to be is within it, the first reading takes it (decision 3030) and the second, the most
        // against the result, takes the value found, as the check did; no distance, within it, as before
        private bool Near(KeptDistances.Reach? distance, double margin)
        {
            if (distance is not { } reach || reach.Found <= margin)
            {
                return true;
            }
            if (reach.Least > margin)
            {
                return false;
            }
            Reading.Doubt();
            return !Reading.AtFound;
        }

        private List<(Shape Shape, double Tolerance, BoundingBox Near)>? _raised;
        private double _facesTolerance;

        // The largest tolerance, the result's too, that widens the margins and depths: for a result made again, its inputs' alone,
        // not one its own making grew (decision 2822)
        public double LargestTolerance => _largestTolerance >= 0 ? _largestTolerance
            : _largestTolerance = remade ? InputTolerance : BooleanVolumes.LargestTolerance(arguments, tools, result);

        public bool Trustworthy => _trustworthy ??= BooleanVolumes.Trustworthy(arguments) && BooleanVolumes.Trustworthy(tools);

        // Whether the result says the object, or the tool, lies inside the other (decision 2952): a cut that left nothing, a
        // common as large as one input, a fuse as large as one (the other inside it)
        public bool ClaimsArgumentInside { get; private set; }

        public bool ClaimsToolInside { get; private set; }

        // Whether the result says the inputs barely overlap, or don't at all: a common of nearly nothing, a cut that removed
        // nearly nothing, a fuse as large as both (decision 2822). Two spheres of radius 100, 1e-6 to 5e-6 apart along x, the
        // second's axis along y, had a common of 9e-10 that passed (review 2 of lane U5)
        public bool ClaimsDisjoint { get; private set; }

        // Whether the inputs are of one volume to the margin and their boxes mostly overlap: near-coincident, where a claim's
        // error can be a thin sliver anywhere over a face, so every face is asked finely
        public bool NearlyOne { get; private set; }

        // Whether a point of an input, inside the other input or not, falls under a claim
        public bool ClaimedHere(bool inOther, bool isArgument) => inOther ? ClaimsDisjoint : Claims(isArgument);

        // What the result claims of the input a point is on, for a message: a cut that left nothing, of the object; a common
        // as large as that input; a fuse as large as the other
        public string ClaimOf(BooleanKind rule, bool isArgument) => rule switch
        {
            BooleanKind.Cut => _empty ? "it's empty" : "it removed nearly all of the object",
            BooleanKind.Intersect => isArgument ? "it's as large as the object" : "it's as large as the tool",
            _ => isArgument ? "it's as large as the tool" : "it's as large as the object",
        };

        private bool _empty;

        public void Claim(BooleanKind rule, double a, double b, double r, double margin, bool empty)
        {
            if (!OneEach)
            {
                return;
            }
            switch (rule)
            {
                case BooleanKind.Cut:
                    if (empty || r <= margin)
                    {
                        ClaimsArgumentInside = true;
                        _empty = empty;
                    }
                    ClaimsDisjoint = !empty && Math.Abs(r - a) <= margin;
                    break;
                case BooleanKind.Intersect:
                    ClaimsArgumentInside = Math.Abs(r - a) <= margin;
                    ClaimsToolInside = Math.Abs(r - b) <= margin;
                    ClaimsDisjoint = r <= margin;
                    break;
                case BooleanKind.Fuse:
                    ClaimsToolInside = Math.Abs(r - a) <= margin;
                    ClaimsArgumentInside = Math.Abs(r - b) <= margin;
                    ClaimsDisjoint = Math.Abs(r - a - b) <= margin;
                    break;
            }
            if ((ClaimsArgumentInside || ClaimsToolInside || ClaimsDisjoint) && Math.Abs(a - b) <= margin)
            {
                BoundingBox one = Argument.Box, other = Tool.Box;
                NearlyOne = !one.IsEmpty && !other.IsEmpty && Overlap(one, other) >= 0.5 * Math.Min(Overlap(one, one), Overlap(other, other));
            }
        }

        public bool Claims(bool isArgument) => isArgument ? ClaimsArgumentInside : ClaimsToolInside;

        // The volume two boxes share
        private static double Overlap(in BoundingBox one, in BoundingBox other)
        {
            double x = Math.Min(one.Maximum.X, other.Maximum.X) - Math.Max(one.Minimum.X, other.Minimum.X);
            double y = Math.Min(one.Maximum.Y, other.Maximum.Y) - Math.Max(one.Minimum.Y, other.Minimum.Y);
            double z = Math.Min(one.Maximum.Z, other.Maximum.Z) - Math.Max(one.Minimum.Z, other.Minimum.Z);
            return x > 0 && y > 0 && z > 0 ? x * y * z : 0;
        }
    }

    // A shape a check asks points of: its classifier and its box, each made when first asked
    private sealed class Classified(Shape shape, FaceIntersectors intersectors, Reading reading)
    {
        private SolidClassifier? _classifier;
        private BoundingBox? _box, _widened;

        public Shape Shape => shape;

        // Its classifier destroyed, if one was made, and not asked again
        public void Destroy() => _classifier?.Destroy();

        public BoundingBox Box => _box ??= shape.BoundsOrThrow(optimal: false);

        // Under the lock of the intersectors it shares with the check's other classifiers (decision 3028): one point at a time
        public Containment StateOf(in Point3D point)
        {
            lock (intersectors.Gate)
            {
                try
                {
                    return BooleanVolumes.StateOf(_classifier ??= new SolidClassifier(shape, intersectors), point);
                }
                catch (Exception) when (intersectors.Fail())
                {
                    // Never: the filter marks the intersectors and lets the exception go on (decision 3124)
                    throw;
                }
            }
        }

        public bool Inside(in Point3D point) => StateOf(point) == Containment.In;

        // Out without a classifier for a point outside the box, which holds the shape and its tolerances, widened by a
        // thousandth of its diagonal (decision 1924's points, unit 13K)
        public Containment Quick(in Point3D point)
        {
            BoundingBox widened = Widened;
            return widened.IsEmpty || widened.Contains(point) ? StateOf(point) : Containment.Out;
        }

        // The box widened by a thousandth of its diagonal: what's outside it is outside the shape
        public BoundingBox Widened
        {
            get
            {
                if (_widened is not { } widened)
                {
                    BoundingBox box = Box;
                    _widened = widened = box.IsEmpty ? box : box.Enlarged(OverlapDepth * box.Minimum.DistanceTo(box.Maximum));
                }
                return widened;
            }
        }

        // Further than the depth from each of the shape's shells: a point at least that far from the box is, without a distance.
        // Excusing is the other way about: where a point that is deep is let off (decision 3030)
        public bool Deep(in Point3D point, double depth, bool excusing = false)
        {
            BoundingBox box = Box;
            if (!box.IsEmpty)
            {
                Point3D low = box.Minimum, high = box.Maximum;
                double x = Math.Max(0, Math.Max(low.X - point.X, point.X - high.X));
                double y = Math.Max(0, Math.Max(low.Y - point.Y, point.Y - high.Y));
                double z = Math.Max(0, Math.Max(low.Z - point.Z, point.Z - high.Z));
                if (Math.Sqrt(x * x + y * y + z * z) >= depth)
                {
                    return true;
                }
            }
            return BooleanVolumes.Deep(point, shape, depth, reading, excusing);
        }
    }

    // The points this thread's checks have classified or measured the distance of, for the tests that hold the checks' cost down
    [ThreadStatic]
    internal static int s_pointsAsked;

    // The checks of decision 1924's points this thread has made, past the tolerance and the faces that let them be asked
    [ThreadStatic]
    internal static int s_pointChecks;

    private static bool Inside(SolidClassifier classifier, in Point3D point) => StateOf(classifier, point) == Containment.In;

    // Whether the point is known to be inside: one that can't be decided isn't, where StateOf would fail the check
    private static bool KnownInside(SolidClassifier classifier, in Point3D point)
    {
        s_pointsAsked++;
        classifier.Perform(point, Tolerances.Linear);
        return classifier.StateOrUnknown() == Containment.In;
    }

    // Classifiers destroyed when a proof is done with them (decision 3023)
    private readonly struct Destroyed(List<SolidClassifier> classifiers) : IDisposable
    {
        public void Dispose()
        {
            foreach (SolidClassifier classifier in classifiers)
            {
                classifier.Destroy();
            }
        }
    }

    private static Containment StateOf(SolidClassifier classifier, in Point3D point)
    {
        s_pointsAsked++;
        classifier.Perform(point, Tolerances.Linear);
        if (classifier.StateOrUnknown() is var state and not Containment.Unknown)
        {
            return state;
        }

        // Kerf (decision 2941): a point the classifier can't decide, tried a hair away each way along the axes, which the
        // check's depths dwarf; where none of those is decided either, the check fails, as it can't vouch for the result
        double hair = 1e-6 * (1 + Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z))));
        foreach (Vector3D step in Beside)
        {
            Point3D nearby = point.Translated(step * hair);
            classifier.Perform(nearby, Tolerances.Linear);
            if (classifier.StateOrUnknown() is var near and not Containment.Unknown)
            {
                return near;
            }
        }

        classifier.Perform(point, Tolerances.Linear);
        return classifier.State();
    }

    private static readonly Vector3D[] Beside =
        [new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1)];

    // Each shell's distance read where a scope keeps them (decision 3046), searched for otherwise; one unsure (its
    // found value at least the depth, the least it is proved to be not) is read as the reading says (decision 3030)
    private static bool Deep(in Point3D point, Shape shape, double depth, Reading reading, bool excusing = false)
    {
        s_pointsAsked++;
        foreach (Shell shell in shape.SubShapes<Shell>())
        {
            if (!Deep(KeptDistances.From(point, shell), depth, reading, excusing))
            {
                return false;
            }
        }
        return true;
    }

    // The unsure distances this thread's checks have read, for the tests
    [ThreadStatic]
    internal static int s_unsure;

    // A distance, or none, at least the depth as the reading reads it
    internal static bool Deep(KeptDistances.Reach? distance, double depth, Reading reading, bool excusing)
    {
        // No distance (its search failed): a point against the result isn't proved deep, and one excused may be, so it is
        // unsure there as an unsure figure is (review 1 of lane DEEP, finding 5)
        if (distance is not { } reach)
        {
            if (!excusing)
            {
                return false;
            }
            reading.Doubt();
            return !reading.AtFound;
        }
        if (reach.Found < depth)
        {
            return false;
        }
        if (reach.Least >= depth)
        {
            return true;
        }
        reading.Doubt();
        return reading.AtFound != excusing;
    }

    private static (double Least, double Most) Bounds(BooleanKind rule, in Measure a, in Measure b) => rule switch
    {
        BooleanKind.Intersect => (0, Math.Min(a.Sum, b.Sum)),
        // A tool's overlaps only make its sum larger, so this bound stays true; the object's largest solid is what's sure of it
        BooleanKind.Cut => (a.Largest - b.Sum, a.Sum),
        BooleanKind.Fuse => (Math.Max(a.Largest, b.Largest), a.Sum + b.Sum),
        _ => throw KernelFaults.Marked(new KernelArgumentOutOfRangeException(nameof(rule))),
    };

    private static string Message(BooleanKind rule, in Measure a, in Measure b, in Measure result, bool negative, double least, double most)
    {
        string name = rule switch
        {
            BooleanKind.Intersect => "common",
            BooleanKind.Cut => "cut",
            _ => "fuse",
        };
        string figures = $"the object's volume is {Figure(a.Sum)}, the tool's {Figure(b.Sum)} and the result's {Figure(result.Sum)}";
        if (negative)
        {
            return $"The {name}'s result is wrong: one of its solids is inside out, with a volume of {Figure(result.Smallest)}; {figures}.";
        }
        string rule1 = rule switch
        {
            BooleanKind.Intersect => "a common can't be larger than the smaller input",
            BooleanKind.Cut when result.Sum > most => "a cut can't be larger than its object",
            BooleanKind.Cut => "a cut can't remove more than its tool",
            BooleanKind.Fuse when result.Sum < least => "a fuse can't be smaller than its largest input",
            _ => "a fuse can't be larger than its inputs together",
        };
        return $"The {name}'s result is wrong: {rule1}; {figures}.";
    }

    private static string Figure(double volume) => volume.ToString("G8", CultureInfo.InvariantCulture);

    private static bool AllSolids(IReadOnlyList<Shape> shapes)
    {
        foreach (Shape shape in shapes)
        {
            if (shape.IsDefault || !AllSolids(shape))
            {
                return false;
            }
        }
        return true;
    }

    private static bool AllSolids(Shape shape)
    {
        switch (shape.Type)
        {
            case ShapeKind.Solid:
                return true;
            case ShapeKind.Compound or ShapeKind.CompositeSolid:
                foreach (Shape child in shape.Children)
                {
                    if (!AllSolids(child))
                    {
                        return false;
                    }
                }
                return true;
            default:
                return false;
        }
    }

    private static bool HasSolid(IReadOnlyList<Shape> shapes)
    {
        foreach (Shape shape in shapes)
        {
            if (shape.SubShapes<Solid>().Any())
            {
                return true;
            }
        }
        return false;
    }

    internal static double LargestTolerance(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape? result)
    {
        var analysis = new ShapeToleranceAnalysis();
        double largest = result is { } made ? analysis.Tolerance(made, 1) : 0;
        foreach (Shape shape in arguments.Concat(tools))
        {
            largest = Math.Max(largest, analysis.Tolerance(shape, 1));
        }
        return largest;
    }

    // An input's volume means something: it's valid, it has a bounded box, and its volume isn't lost in that box
    private static bool Trustworthy(IReadOnlyList<Shape> shapes)
    {
        foreach (Shape shape in shapes)
        {
            if (!shape.Validate().IsValid)
            {
                return false;
            }
            foreach (Solid solid in shape.SubShapes<Solid>())
            {
                BoundingBox box = solid.BoundsOrThrow(optimal: false);
                Vector3D size = box.Maximum - box.Minimum;
                double room = Math.Abs(size.X * size.Y * size.Z);
                if (!double.IsFinite(room) || room >= 1e60 || VolumeOf(solid) < room * SmallestOfBox)
                {
                    return false;
                }
            }
        }
        return true;
    }

    // A shape's volume as Measured integrates it, kept with its TShape when frozen (decision 2000): at a rigid placement, the
    // TShape's in its own frame, signed by the orientation, as a volume doesn't change under a motion, so a solid moved about is
    // measured once (decision 3020)
    internal static double VolumeOf(Shape shape) => KeptVolumes.OfCheck(shape);

    // What a side's solids hold
    private struct Measure
    {
        public int Count;
        public double Sum;
        public double Largest;
        public double Smallest;

        public void Add(Shape shape)
        {
            if (shape.Type == ShapeKind.Solid)
            {
                double volume = VolumeOf(shape);
                Smallest = Count == 0 ? volume : Math.Min(Smallest, volume);
                Largest = Count == 0 ? volume : Math.Max(Largest, volume);
                Sum += volume;
                Count++;
                return;
            }
            foreach (Shape child in shape.Children)
            {
                Add(child);
            }
        }
    }
}
