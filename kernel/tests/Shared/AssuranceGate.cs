// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using System.Globalization;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.Tests;

/// <summary>
/// The corpus audit gate at the kernel's level (decision 99301, the certificates design's C8.3): every edge of a result
/// that bounds a face gets its figure (<see cref="EdgeFigures.Of"/>, the edge audit of Kerf.Modeling's <c>Verify</c>), and
/// an edge whose tolerance understates its distance from its faces past the rounding margin <c>Verify</c> allows is an
/// <see cref="Understatement"/>. The existing ones are listed in <c>assurance-understated.tsv</c> (<see cref="Ledger"/>),
/// which only shrinks: one not listed, or worse than its row, fails the run.
/// </summary>
/// <remarks>
/// <para>One audit per run of a case: an edge met again with the same faces (a sub-shape bound by <c>explode</c>, a copy of the
/// variable) is audited once, by the first result that holds it; an edge on a face it wasn't audited against before is
/// audited against that face only.</para>
/// <para>Bounded: an edge's proof is cut at <see cref="EdgeFigures.DefaultBudget"/> pieces (then measured on every knot span),
/// and a case's audit at <see cref="EdgeLimit"/> edges, past which edges are counted as unaudited, never passed over silently
/// (<see cref="Audit.Unaudited"/>).</para>
/// </remarks>
internal static class AssuranceGate
{
    /// <summary>The ledger's file name, beside the test assembly (kernel/tests/Shared/assurance-understated.tsv).</summary>
    public const string LedgerName = "assurance-understated.tsv";

    /// <summary>Whether the gate is on: by default; <c>KERF_ASSURANCE_GATE=0</c> turns it off (to time a run without it).</summary>
    public static bool IsOn => Environment.GetEnvironmentVariable("KERF_ASSURANCE_GATE") != "0";

    /// <summary>
    /// The most edges one case's audit proves or measures; past it the rest are counted, not audited (decision 99301: the
    /// cost bound, deterministic so the ledger is the same on any machine). <c>KERF_ASSURANCE_EDGES</c> sets another.
    /// </summary>
    public static int EdgeLimit { get; } =
        int.TryParse(Environment.GetEnvironmentVariable("KERF_ASSURANCE_EDGES"), NumberStyles.Integer, CultureInfo.InvariantCulture, out int n) && n >= 0 ? n : DefaultEdgeLimit;

    /// <summary>
    /// The most pieces the proof cuts one curve on a face into (<see cref="EdgeFigures.Of"/>'s budget); past it the edge is
    /// measured on every knot span instead. <c>KERF_ASSURANCE_BUDGET</c> sets another.
    /// </summary>
    public static int ProofBudget { get; } =
        int.TryParse(Environment.GetEnvironmentVariable("KERF_ASSURANCE_BUDGET"), NumberStyles.Integer, CultureInfo.InvariantCulture, out int b) && b >= 1 ? b : EdgeFigures.DefaultBudget;

    /// <summary>An edge whose audit takes longer is listed (<see cref="Audit.Slow"/>).</summary>
    public const double SlowMilliseconds = 500;

    /// <summary>
    /// The share of a corpus case's own time its audit may take beyond <see cref="AllowanceFloor"/> (decision 99301: the
    /// gate's cost on a full run within the owner's 5 to 15 %).
    /// </summary>
    public const double AllowanceShare = 0.10;

    /// <summary>The share of a case's own time its screen may take beyond <see cref="AllowanceFloor"/> (round 3).</summary>
    public const double ScreenShare = 0.05;

    /// <summary>The audit time every corpus case is allowed, however quick the case.</summary>
    public static readonly TimeSpan AllowanceFloor = TimeSpan.FromMilliseconds(10);

    /// <summary>
    /// Whether every audit is made in full, without the time allowance (<c>KERF_ASSURANCE_FULL=1</c>): to build the ledger,
    /// or to audit a corpus completely.
    /// </summary>
    public static bool IsFull => Environment.GetEnvironmentVariable("KERF_ASSURANCE_FULL") == "1";

    /// <summary>The default <see cref="EdgeLimit"/>.</summary>
    public const int DefaultEdgeLimit = 20000;

    // The rounding margin of Kerf.Modeling's Verify (decision 98603, round 4): a millionth of the tolerance and 50 ε of the
    // largest coordinate the shape reaches (ToleranceRule.NumericFactor)
    private const double Relative = 1e-6;
    private const double NumericFactor = 50 * 2.220446049250313e-16;

    /// <summary>
    /// An edge whose tolerance (<paramref name="Stated"/>) understates its distance from its faces (<paramref name="Found"/>:
    /// proved reached where <paramref name="Basis"/> is AtLeast, measured on every knot span where it is Measured).
    /// </summary>
    /// <param name="Case">The case (a corpus case's id, or a test's name).</param>
    /// <param name="Command">The command (or operation) that made the result the edge was first audited in.</param>
    /// <param name="Variable">The variable (or result's name) it was bound to.</param>
    /// <param name="Edge">The edge's index (1-based) among the result's edges that bound faces.</param>
    /// <param name="At">The middle of its 3D curve: the edge's identity in the ledger (the index is only a hint).</param>
    /// <param name="Found">The distance found: for AtLeast, a point proved that far (a lower bound of the largest, not the
    /// largest); for Measured, the largest found on every knot span.</param>
    /// <param name="Origin">Where the row comes from (<see cref="Origins"/>): "input", an edge as a file read gave it;
    /// "inherited", an edge a later result kept from a read (the same middle and stated tolerance as an input row of the
    /// case); "made", an edge of a result Kerf made. Empty in an audit's findings.</param>
    public sealed record Understatement(string Case, string Command, string Variable, int Edge, Point3D At, double Stated, double Found, string Basis,
                                        string Origin = "")
    {
        /// <summary>How many times its tolerance the distance found is: a proved lower bound where the basis is AtLeast.</summary>
        public double Ratio => Found / Math.Max(Stated, double.Epsilon);

        public string ToRow() => string.Join('\t', Case, Command, Variable, Edge.ToString(CultureInfo.InvariantCulture),
            At.X.ToString("G9", CultureInfo.InvariantCulture), At.Y.ToString("G9", CultureInfo.InvariantCulture), At.Z.ToString("G9", CultureInfo.InvariantCulture),
            Stated.ToString("R", CultureInfo.InvariantCulture), Found.ToString("R", CultureInfo.InvariantCulture), Basis, Origin);

        public static Understatement FromRow(string theRow)
        {
            string[] f = theRow.Split('\t');
            if (f.Length != 11)
            {
                throw new FormatException($"{LedgerName}: a row has {f.Length} columns, not 11: {theRow}");
            }

            static double D(string s) => double.Parse(s, NumberStyles.Float, CultureInfo.InvariantCulture);
            return new Understatement(f[0], f[1], f[2], int.Parse(f[3], CultureInfo.InvariantCulture), new Point3D(D(f[4]), D(f[5]), D(f[6])), D(f[7]), D(f[8]), f[9], f[10]);
        }

        /// <summary>Whether <paramref name="theOther"/>'s middle is this row's, within a millionth of its size (the G9 of the file).</summary>
        public bool SameEdge(Point3D theOther) => SameMiddle(At, theOther);

        /// <summary>Whether this row is of <paramref name="theFound"/>'s edge: the same case, command and variable (a variable a
        /// shape-fix command rebinds holds another result), and the same middle; the index alone never makes the same edge.</summary>
        public bool IsOf(Understatement theFound) =>
            Case == theFound.Case && Command == theFound.Command && Variable == theFound.Variable && SameEdge(theFound.At);

        /// <summary>
        /// Whether this row of the ledger covers <paramref name="theFound"/>: of its edge (<see cref="IsOf"/>) and no worse (its
        /// ratio at most this row's, by a millionth for rounding). A change that raises a stated tolerance honestly or finds a
        /// smaller distance only lowers the ratio; one that finds a larger distance (a denser measure) is a finding, not covered.
        /// <see cref="Judge"/> matches rows to findings one to one.
        /// </summary>
        public bool Covers(Understatement theFound) => IsOf(theFound) && theFound.Ratio <= Ratio * (1 + 1e-6);
    }

    /// <summary>The origins of ledger rows: "input" (in <see cref="InputsName"/>), "inherited" and "made".</summary>
    public static readonly string[] Origins = ["input", "inherited", "made"];

    // Two middles of one edge: within a millionth of the larger coordinate (the ledger's G9, with room)
    private static bool SameMiddle(Point3D a, Point3D b) =>
        a.DistanceTo(b) <= 1e-6 * Math.Max(1, Math.Max(Math.Abs(a.X), Math.Max(Math.Abs(a.Y), Math.Abs(a.Z))));

    public const string Header = "case\tcommand\tvariable\tedge\tx\ty\tz\tstated\tfound\tbasis\torigin";

    /// <summary>The ledger of the edges file reads gave (origin "input"), apart: what Kerf makes is <see cref="LedgerName"/>'s.</summary>
    public const string InputsName = "assurance-inputs.tsv";

    /// <summary>The pinned counts of edges each case's audit skips, by the reason (decision 99301, the review's F4).</summary>
    public const string SkippedName = "assurance-skipped.tsv";

    private static IReadOnlyList<Understatement> ReadFile(string theName)
    {
        string aPath = Path.Combine(AppContext.BaseDirectory, theName);
        return File.Exists(aPath) ? Read(File.ReadAllLines(aPath)) : throw new FileNotFoundException($"No {theName} beside the tests", aPath);
    }

    private static readonly Lazy<IReadOnlyList<Understatement>> s_made = new(() => ReadFile(LedgerName));
    private static readonly Lazy<IReadOnlyList<Understatement>> s_inputs = new(() => ReadFile(InputsName));
    private static readonly Lazy<ILookup<string, Understatement>> s_byCase = new(() => Ledger.ToLookup(r => r.Case, StringComparer.Ordinal));

    /// <summary>The rows of what Kerf made and kept (origins "made" and "inherited": kernel/tests/Shared/assurance-understated.tsv).</summary>
    public static IReadOnlyList<Understatement> Made => s_made.Value;

    /// <summary>The rows of what file reads gave (origin "input": kernel/tests/Shared/assurance-inputs.tsv).</summary>
    public static IReadOnlyList<Understatement> Inputs => s_inputs.Value;

    /// <summary>The ledger: every understatement known, one row each, both files.</summary>
    public static IReadOnlyList<Understatement> Ledger => [.. Made, .. Inputs];

    /// <summary>The ledger's rows of a case.</summary>
    public static IReadOnlyList<Understatement> RowsOf(string theCase) => [.. s_byCase.Value[theCase]];

    private static readonly Lazy<IReadOnlyDictionary<(string Case, string Reason), int>> s_skipped = new(() =>
    {
        string aPath = Path.Combine(AppContext.BaseDirectory, SkippedName);
        var aPins = new Dictionary<(string, string), int>();
        foreach (string aLine in File.ReadAllLines(aPath).Where(l => l.Length > 0 && !l.StartsWith('#')).Skip(1))
        {
            string[] f = aLine.Split('\t');
            aPins[(f[0], f[1])] = int.Parse(f[2], CultureInfo.InvariantCulture);
        }

        return aPins;
    });

    /// <summary>The pinned skip counts, by case and reason (<see cref="SkippedName"/>).</summary>
    public static IReadOnlyDictionary<(string Case, string Reason), int> SkippedPins => s_skipped.Value;

    /// <summary>The ledger's rows of <paramref name="theLines"/> (its header first, '#' lines comments).</summary>
    public static IReadOnlyList<Understatement> Read(IEnumerable<string> theLines)
    {
        List<string> aLines = [.. theLines.Where(l => l.Length > 0 && !l.StartsWith('#'))];
        if (aLines.Count == 0 || aLines[0] != Header)
        {
            throw new FormatException($"{LedgerName}: the first line is the header: {Header}");
        }

        return [.. aLines.Skip(1).Select(Understatement.FromRow)];
    }

    /// <summary>
    /// One run's audit: what it found, what it did, what it cost.
    /// </summary>
    /// <param name="theCase">The case.</param>
    /// <param name="theRunClock">The time since the case began, audit and all, where the audit's time is to be bounded by the
    /// case's own (<see cref="AllowanceShare"/> of it and <see cref="AllowanceFloor"/>, decision 99301); null (or
    /// <see cref="IsFull"/>) for no bound. Past the allowance, an edge the screen didn't flag isn't audited and is counted
    /// (<see cref="OverBudget"/>); a flagged edge is always audited.</param>
    /// <param name="theKnown">The ledger's rows of the case: on a default run an edge one of them is of isn't audited again, and is
    /// counted (<see cref="Known"/>), so the known understatements don't use the allowance up (the review's F2).</param>
    /// <param name="theShare">The audits' share of the case's time (<see cref="AllowanceShare"/>; a test may give another).</param>
    public sealed class Audit(string theCase, Func<TimeSpan>? theRunClock = null, IReadOnlyList<Understatement>? theKnown = null,
                              double theShare = AllowanceShare)
    {
        // The time the always-audits took (flagged, known): outside the allowance
        private TimeSpan myAlwaysTime;
        private int myDense;
        private TimeSpan myScreenTime;
        // Each face's placed surface, made once a result (a located face's is a copy: an import's thousands of edges made it
        // again for every edge)
        private readonly Dictionary<Shape, Surface?> mySurfaces = new(ShapeComparer.Same);

        private Surface? Surfaces(Face theFace)
        {
            if (!mySurfaces.TryGetValue(theFace.AsShape(), out Surface? aSurface))
            {
                mySurfaces[theFace.AsShape()] = aSurface = theFace.TryGetSurface(out Surface? anOwn) ? anOwn : null;
            }

            return aSurface;
        }

        /// <summary>The edges past the screen's share of the case's time (<see cref="ScreenShare"/>): not screened, counted.</summary>
        public int Unscreened { get; private set; }
        private readonly Dictionary<(string Command, string Variable), List<Point3D>> myAuditedAt = [];

        private readonly HashSet<(Shape Edge, Shape Face)> mySeen = new(PairComparer.Instance);
        private readonly List<Understatement> myFound = [];
        private readonly List<(Edge Edge, List<Face> Faces)> myFoundEdges = [];
        private readonly Dictionary<string, int> mySkipped = new(StringComparer.Ordinal);
        private readonly Stopwatch myClock = new();
        // The edges the screen passed whose audit was begun: what EdgeLimit counts
        private int myOthers;
        private readonly List<(string Command, string Variable, int Edge, TimeSpan Time, string Basis, string Reason)> mySlow = [];

        /// <summary>The edges whose audit took over <see cref="SlowMilliseconds"/>, to see where its time goes.</summary>
        public IReadOnlyList<(string Command, string Variable, int Edge, TimeSpan Time, string Basis, string Reason)> Slow => mySlow;

        public string Case { get; } = theCase;

        /// <summary>The understatements found, in the order found.</summary>
        public IReadOnlyList<Understatement> Found => myFound;

        /// <summary>The edges of <see cref="Found"/>, in its order, with the faces each was audited against: to measure again.</summary>
        public IReadOnlyList<(Edge Edge, List<Face> Faces)> FoundEdges => myFoundEdges;

        /// <summary>The results audited (bound shapes with a face).</summary>
        public int Results { get; private set; }

        /// <summary>The edges audited: given a figure.</summary>
        public int Edges { get; private set; }

        /// <summary>The edges proved within their tolerances.</summary>
        public int Proved { get; private set; }

        /// <summary>The edges the screen flagged (a sample past the tolerance), each audited whatever the allowance.</summary>
        public int Flagged { get; private set; }

        /// <summary>The edges the screen found within <see cref="NearRatio"/> of their tolerances whose audit was begun (the first
        /// the allowance takes).</summary>
        public int Near { get; private set; }

        /// <summary>The edges past <see cref="EdgeLimit"/>, counted and not audited.</summary>
        public int Unaudited { get; private set; }

        /// <summary>The edges the screen passed that the time allowance left unaudited (or cut part way), counted.</summary>
        public int OverBudget { get; private set; }

        /// <summary>The edges with nothing to audit or whose figure failed, by the reason.</summary>
        public IReadOnlyDictionary<string, int> Skipped => mySkipped;

        /// <summary>The time the audit took.</summary>
        public TimeSpan Time => myClock.Elapsed;

        /// <summary>Whether every edge met was audited (none past the limit or the allowance).</summary>
        public bool IsComplete => Unaudited == 0 && OverBudget == 0 && Known == 0 && Unscreened == 0;

        /// <summary>Whether the edge (the command and variable that first held it, its index there) was audited: a ledger row of
        /// it not found is gone.</summary>
        public bool WasAudited(string theCommand, string theVariable, Point3D theMiddle) =>
            myAuditedAt.TryGetValue((theCommand, theVariable), out List<Point3D>? aMiddles) && aMiddles.Any(m => SameMiddle(m, theMiddle));

        /// <summary>The middles of the edges audited (given a figure) in what <paramref name="theCommand"/> bound to
        /// <paramref name="theVariable"/>.</summary>
        public IReadOnlyList<Point3D> AuditedAt(string theCommand, string theVariable) =>
            myAuditedAt.TryGetValue((theCommand, theVariable), out List<Point3D>? aMiddles) ? aMiddles : [];

        /// <summary>The edges a ledger row is of that a default run left unaudited (audited on a full run).</summary>
        public int Known { get; private set; }

        /// <summary>
        /// Audits <paramref name="theShape"/>, the result <paramref name="theCommand"/> bound to <paramref name="theVariable"/>:
        /// each edge on a face, against the faces it wasn't audited against before. Never throws but for a cancellation.
        /// </summary>
        /// <returns>The time it took.</returns>
        public TimeSpan Observe(string theCommand, string theVariable, in Shape theShape)
        {
            TimeSpan aBefore = myClock.Elapsed;
            myClock.Start();
            try
            {
                Audited(theCommand, theVariable, theShape);
            }
            finally
            {
                myClock.Stop();
            }

            return myClock.Elapsed - aBefore;
        }

        private void Skip(string theWhy) => mySkipped[theWhy] = mySkipped.GetValueOrDefault(theWhy) + 1;

        // On the public API alone (the reliability tests have no other): Kerf.Modeling's AssuranceAudit.AuditEdges, every edge
        // with the faces it bounds, in the order the faces give them. First the screen, on every edge: those it flags are
        // audited at once, whatever the time; then the others, in order, while the allowance lasts
        private void Audited(string theCommand, string theVariable, in Shape theShape)
        {
            if (theShape.IsDefault)
            {
                return;
            }

            var aByEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
            var anOrder = new List<Edge>();
            foreach (Face aFace in theShape.SubShapes<Face>())
            {
                foreach (Edge anEdge in aFace.SubShapes<Edge>())
                {
                    if (!aByEdge.TryGetValue(anEdge.AsShape(), out List<Face>? aList))
                    {
                        aByEdge[anEdge.AsShape()] = aList = [];
                        anOrder.Add(anEdge);
                    }

                    if (!aList.Any(f => f.IsSame(aFace.AsShape())))
                    {
                        aList.Add(aFace);
                    }
                }
            }

            double aFloor = double.NaN;
            var aToAudit = new List<(int Index, Edge Edge, List<Face> Faces, double Ratio)>();
            for (int i = 0; i < anOrder.Count; i++)
            {
                Edge anEdge = anOrder[i];
                List<Face> aNew = [.. aByEdge[anEdge.AsShape()].Where(f => mySeen.Add((anEdge.AsShape(), f.AsShape())))];
                if (aNew.Count == 0 || anEdge.IsDegenerate)
                {
                    // seen; or degenerated, whose claim is its vertex's (Verify audits it there)
                    continue;
                }

                if (double.IsNaN(aFloor))
                {
                    aFloor = NumericFactor * Extent(theShape);
                }

                if (anEdge.TryGetCurve(out _, out Interval aRange) && IsInfinite(aRange))
                {
                    Skip("an infinite range: nothing finite to audit");
                    continue;
                }

                long aScreening = Stopwatch.GetTimestamp();
                // The screen's own share of the case's time (an import of thousands of edges): past it an edge isn't screened,
                // and waits, last, for the allowance; counted
                if (theRunClock is not null && !IsFull
                    && myScreenTime > ScreenShare * (theRunClock() - myClock.Elapsed) + AllowanceFloor)
                {
                    Unscreened++;
                    aToAudit.Add((i + 1, anEdge, aNew, -1));
                    continue;
                }

                double aRatio = Screen(anEdge, aNew, aFloor, myDense < DenseLimit, Surfaces);
                if (aRatio is >= DenseFrom and <= 1)
                {
                    myDense++;
                }

                // the screen has its own share: outside the audits' allowance, as the always-audits are
                TimeSpan aScreen = Stopwatch.GetElapsedTime(aScreening);
                myAlwaysTime += aScreen;
                myScreenTime += aScreen;
                aToAudit.Add((i + 1, anEdge, aNew, aRatio));
            }

            if (aToAudit.Count == 0)
            {
                return;
            }

            Results++;
            // The screen's worst first (stable, so the order is the same on any run): the flagged, up to AlwaysLimit of them a
            // case, whatever the time; then the rest, nearest their tolerance first, while the allowance lasts
            List<Understatement> aKnownHere = theKnown is null ? [] : [.. theKnown.Where(r => r.Command == theCommand && r.Variable == theVariable)];
            foreach (var (anIndex, anEdge, aFaces, aRatio) in aToAudit.OrderByDescending(e => e.Ratio))
            {
                bool isFlagged = aRatio > 1;
                bool isKnown = aKnownHere.Count > 0 && Middle(anEdge) is var aMiddle && aKnownHere.Any(r => r.SameEdge(aMiddle));
                if (isKnown && theRunClock is not null && !IsFull)
                {
                    // An understatement the ledger holds: not audited again on a default run (re-proving OCCT's lying input
                    // edges cost bug27015 30 s), so the allowance goes to the others; counted, and audited on a full run
                    Known++;
                    continue;
                }

                bool isAlways = isFlagged && (IsFull || theRunClock is null || Flagged < AlwaysLimit);
                if (!isAlways && myOthers >= EdgeLimit)
                {
                    Unaudited++;
                    continue;
                }

                TimeSpan? aLeft = null;
                if (!isAlways && theRunClock is not null && !IsFull)
                {
                    // the share of the case's own time so far (its time less the audit's), less what the audit took past the
                    // always-audits (theirs is outside it)
                    aLeft = theShare * (theRunClock() - myClock.Elapsed) + AllowanceFloor - (myClock.Elapsed - myAlwaysTime);
                    if (aLeft <= TimeSpan.Zero)
                    {
                        OverBudget++;
                        continue;
                    }
                }

                if (isAlways)
                {
                    Flagged++;
                }
                else
                {
                    myOthers++;
                }

                if (!isFlagged && aRatio >= NearRatio)
                {
                    Near++;
                }

                Result<EdgeFigure> aMade;
                long aStart = Stopwatch.GetTimestamp();
                using var anAlways = new AlwaysTimer(this, isAlways, aStart);
                using var aLimit = aLeft is { } aRemaining ? new CancellationTokenSource(aRemaining) : null;
                try
                {
                    using (aLimit is null ? default : Cancellation.Use(aLimit.Token))
                    {
                        aMade = EdgeFigures.Of(anEdge, aFaces, ProofBudget);
                    }
                }
                catch (OperationCanceledException) when (aLimit is { IsCancellationRequested: true })
                {
                    OverBudget++;
                    if (Stopwatch.GetElapsedTime(aStart) is { TotalMilliseconds: > SlowMilliseconds } aLate)
                    {
                        mySlow.Add((theCommand, theVariable, anIndex, aLate, "cut", $"heard the allowance's cancel {(aLate - aLeft!.Value).TotalMilliseconds:F0} ms late"));
                    }

                    continue;
                }
                catch (Exception anError) when (anError is not (OperationCanceledException or OutOfMemoryException))
                {
                    Skip("its figure threw: " + anError.GetType().Name);
                    continue;
                }

                // A cancel that fell during the call and was swallowed on the way (a curve on a face not made, so measured at
                // +∞) leaves a figure that isn't the edge's: the edge is past the allowance, not understated
                if (aLimit is { IsCancellationRequested: true })
                {
                    OverBudget++;
                    continue;
                }

                if (!aMade.TryGetValue(out EdgeFigure? aFigure))
                {
                    Skip("its figure failed");
                    continue;
                }

                if (!aFigure.Distance.IsStated)
                {
                    Skip(aFigure.Reason ?? "nothing to audit");
                    continue;
                }

                // Measured at +∞: nothing was measured (EdgeFigures states nothing there since decision 99304; kept against a
                // figure of another source): nothing is understated; counted, never passed over
                if (double.IsPositiveInfinity(aFigure.Distance.Value))
                {
                    Skip("measured at +∞: nothing measured");
                    continue;
                }

                Edges++;
                if (!myAuditedAt.TryGetValue((theCommand, theVariable), out List<Point3D>? anAt))
                {
                    myAuditedAt[(theCommand, theVariable)] = anAt = [];
                }

                anAt.Add(Middle(anEdge));
                if (Stopwatch.GetElapsedTime(aStart) is { TotalMilliseconds: > SlowMilliseconds } aSlow)
                {
                    mySlow.Add((theCommand, theVariable, anIndex, aSlow, aFigure.Distance.Basis.ToString(), aFigure.Reason ?? ""));
                }

                if (aFigure.Distance.Basis == FigureBasis.Proved)
                {
                    Proved++;
                }

                if (Beyond(aFigure, aFloor))
                {
                    myFound.Add(new Understatement(Case, theCommand, theVariable, anIndex, Middle(anEdge), aFigure.Tolerance, aFigure.Distance.Value,
                                                   aFigure.Distance.Basis.ToString()));
                    myFoundEdges.Add((anEdge, aFaces));
                }
            }
        }

        // Adds an always-audit's time to myAlwaysTime when it ends, however it ends
        private readonly struct AlwaysTimer(Audit theAudit, bool isAlways, long theStart) : IDisposable
        {
            public void Dispose()
            {
                if (isAlways)
                {
                    theAudit.myAlwaysTime += Stopwatch.GetElapsedTime(theStart);
                }
            }
        }

        /// <summary>A line of the audit's counts.</summary>
        public string Summary()
            => string.Create(CultureInfo.InvariantCulture,
                $"{Results} results, {Edges} edges audited ({Proved} proved, {Flagged} flagged by the screen, {Known} known to the ledger, {Near} near), {myFound.Count} understated, "
                + $"{OverBudget} past the time allowance, {Unscreened} unscreened, {Unaudited} past the limit of {EdgeLimit}, "
                + $"{mySkipped.Values.Sum()} skipped{(mySkipped.Count > 0 ? " (" + string.Join("; ", mySkipped.Select(s => $"{s.Value}: {s.Key}")) + ")" : "")}, "
                + $"{Time.TotalMilliseconds:F0} ms");
    }

    /// <summary>The screen's samples on an edge's range: even, ends included.</summary>
    public const int ScreenSamples = 64;

    /// <summary>
    /// The screen (decision 99301): the largest of |C(t) − S(c(t))| at <see cref="ScreenSamples"/> even parameters on each curve
    /// on a face (a seam's two), over the edge's tolerance with the rounding margin: past 1, a sample lies past the tolerance
    /// (the edge is flagged); near 1, it nearly does. Cheap (no proof, no refinement), so every edge gets it whatever the time
    /// allowance: an edge it flags (up to <see cref="AlwaysLimit"/> a case) is audited in full, so an understatement a
    /// sample shows is found on every run; the others are audited nearest their tolerance first while the allowance lasts.
    /// It decides only the order and what the allowance may leave: the figures are <see cref="EdgeFigures.Of"/>'s.
    /// </summary>
    /// <returns>The ratio; +∞ where a curve couldn't be evaluated (the audit will say why); 0 for nothing to sample.</returns>
    public static double Screen(in Edge theEdge, IReadOnlyList<Face> theFaces, double theFloor, Func<Face, Surface?>? theSurfaces = null)
    {
        // An edge the coarse screen finds near its tolerance is sampled again, densely, its largest refined: an
        // understatement by a hair between 64 samples (the review's plants at 0.99 of the distance) is flagged so
        double aCoarse = Screen(theEdge, theFaces, theFloor, ScreenSamples, theSurfaces);
        return aCoarse is >= DenseFrom and <= 1 ? Math.Max(aCoarse, Screen(theEdge, theFaces, theFloor, DenseSamples, theSurfaces)) : aCoarse;
    }

    /// <summary>The screen, coarse only where <paramref name="isDense"/> is false.</summary>
    public static double Screen(in Edge theEdge, IReadOnlyList<Face> theFaces, double theFloor, bool isDense, Func<Face, Surface?>? theSurfaces = null) =>
        isDense ? Screen(theEdge, theFaces, theFloor, theSurfaces) : Screen(theEdge, theFaces, theFloor, ScreenSamples, theSurfaces);

    /// <summary>The most edges a case's screen samples densely (the screen's own cost bound: an import whose every tolerance is
    /// its measured largest has thousands near); past it the coarse ratio stands.</summary>
    public const int DenseLimit = 50;

    /// <summary>The screen's samples on an edge whose coarse ratio is from <see cref="DenseFrom"/> to 1, its largest refined.</summary>
    public const int DenseSamples = 2048;

    /// <summary>The coarse ratio from which the screen samples an edge densely.</summary>
    public const double DenseFrom = 0.95;

    private static double Screen(in Edge theEdge, IReadOnlyList<Face> theFaces, double theFloor, int theSamples, Func<Face, Surface?>? theSurfaces)
    {
        double aLargest = 0;
        try
        {
            if (!theEdge.TryGetCurve(out Curve3D? aCurve, out Interval aRange) || IsInfinite(aRange))
            {
                return 0;
            }

            double aLimit = theEdge.Tolerance * (1 + Relative) + theFloor;
            foreach (Face aFace in theFaces)
            {
                Surface? aSurface = theSurfaces is null ? aFace.TryGetSurface(out Surface? anOwn) ? anOwn : null : theSurfaces(aFace);
                if (aSurface is null)
                {
                    continue;
                }

                foreach (Edge aSide in theEdge.IsSeam(aFace) ? [theEdge, theEdge.Reversed()] : new[] { theEdge })
                {
                    if (aSide.CurveOnFace(aFace) is not { IsSuccess: true, Value: { } anOn })
                    {
                        continue;
                    }

                    double F(double t)
                    {
                        Point2D uv = anOn.Curve.Evaluate(t);
                        return aCurve.Evaluate(t).DistanceTo(aSurface.Evaluate(uv.X, uv.Y)) / aLimit;
                    }

                    int aBest = 0;
                    double aBestValue = -1;
                    for (int k = 0; k <= theSamples; k++)
                    {
                        double d = F(aRange.At((double)k / theSamples));
                        if (d > aBestValue)
                        {
                            (aBestValue, aBest) = (d, k);
                        }
                    }

                    aLargest = Math.Max(aLargest, aBestValue);
                    if (theSamples > ScreenSamples)
                    {
                        // the largest refined between its neighbours (golden section)
                        double lo = aRange.At(Math.Max(0, aBest - 1) / (double)theSamples), hi = aRange.At(Math.Min(theSamples, aBest + 1) / (double)theSamples);
                        for (int it = 0; it < 60; it++)
                        {
                            double m1 = lo + ((hi - lo) * 0.382), m2 = lo + ((hi - lo) * 0.618);
                            if (F(m1) > F(m2))
                            {
                                hi = m2;
                            }
                            else
                            {
                                lo = m1;
                            }
                        }

                        aLargest = Math.Max(aLargest, F(0.5 * (lo + hi)));
                    }
                }
            }
        }
        catch (Exception anError) when (anError is not (OperationCanceledException or OutOfMemoryException))
        {
            return double.PositiveInfinity;
        }

        return double.IsNaN(aLargest) ? double.PositiveInfinity : aLargest;
    }

    /// <summary>
    /// The most flagged edges a case audits whatever the time allowance (the screen's worst first); past it they wait for the
    /// allowance as the others do. An import whose tolerances understate hundreds of edges (tr9_r1001 before lane SFX: 786
    /// flagged, 132 s to audit in full against 13 s to read) would otherwise cost ten times its case.
    /// </summary>
    public const int AlwaysLimit = 50;

    /// <summary>
    /// A screen ratio from which an edge counts as near its tolerance (<see cref="Audit.Near"/>): the screen's order puts it
    /// first among those the allowance takes. Not audited whatever the time: an edge whose tolerance is its measured
    /// largest (a section's; every edge of an import since lane SFX) sits here, and its proof spends its budget at rounding,
    /// up to 56 s an edge (de/step_4/E9): audited always, they cost 13 % of the corpus's time.
    /// </summary>
    public const double NearRatio = 0.98;

    // A range at the kernel's infinity (2e100, Precision.Infinite) or past it: an infinite prism's or plane's edge, which has
    // nothing finite to audit (EdgeFigures measures it at 2e100 there)
    private static bool IsInfinite(Interval theRange) =>
        theRange.IsInfinite || Math.Abs(theRange.Minimum) >= 1e100 || Math.Abs(theRange.Maximum) >= 1e100;

    /// <summary>Past its tolerance by more than rounding: Kerf.Modeling's <c>AssuranceAudit.Beyond</c>.</summary>
    public static bool Beyond(EdgeFigure theFigure, double theFloor) =>
        theFigure.IsUnderstated && theFigure.Distance.Value > theFigure.Tolerance * (1 + Relative) + theFloor;

    /// <summary>
    /// The ledger's verdict on an audit: the understatements it found that no row covers (new, or worse than their rows), and
    /// the rows of its case whose edges it audited and didn't find understated (gone: the ledger is to shrink). Rows are matched
    /// to findings one to one, by edge (<see cref="Understatement.IsOf"/>: its middle; the index breaks ties), so one row never
    /// covers two edges.
    /// </summary>
    public static (List<Understatement> Uncovered, List<Understatement> Gone) Judge(Audit theAudit, IReadOnlyList<Understatement>? theLedger = null,
                                                                                   bool theGoneCounts = true)
    {
        List<Understatement> aRows = [.. theLedger is null ? RowsOf(theAudit.Case) : theLedger.Where(r => r.Case == theAudit.Case)];
        return Judge(theAudit.Found, theAudit.WasAudited, aRows, theGoneCounts);
    }

    /// <summary><see cref="Judge(Audit, IReadOnlyList{Understatement}?, bool)"/> on findings and rows given.</summary>
    public static (List<Understatement> Uncovered, List<Understatement> Gone) Judge(IReadOnlyList<Understatement> theFound,
        Func<string, string, Point3D, bool> theWasAudited, IReadOnlyList<Understatement> aRows, bool theGoneCounts = true)
    {
        bool[] isUsed = new bool[aRows.Count];
        var anUncovered = new List<Understatement>();
        foreach (Understatement f in theFound)
        {
            int aMatch = -1;
            for (int k = 0; k < aRows.Count; k++)
            {
                if (!isUsed[k] && aRows[k].IsOf(f) && (aMatch < 0 || aRows[k].Edge == f.Edge && aRows[aMatch].Edge != f.Edge))
                {
                    aMatch = k;
                }
            }

            if (aMatch < 0)
            {
                anUncovered.Add(f);
                continue;
            }

            isUsed[aMatch] = true;
            if (!aRows[aMatch].Covers(f))
            {
                anUncovered.Add(f);
            }
        }

        List<Understatement> aGone = theGoneCounts
            ? [.. aRows.Where((r, k) => !isUsed[k] && theWasAudited(r.Command, r.Variable, r.At))]
            : [];
        return (anUncovered, aGone);
    }

    /// <summary>
    /// The skips the pins don't allow: a reason a case's audit skipped more edges for than <see cref="SkippedName"/> pins (a
    /// change that makes a figure fail or throw, or drops a curve on a face, fails the gate), or, where the audit was complete,
    /// fewer (the pin is to come down).
    /// </summary>
    public static List<string> SkipsBeyondPins(Audit theAudit, IReadOnlyDictionary<(string Case, string Reason), int>? thePins = null)
    {
        IReadOnlyDictionary<(string Case, string Reason), int> aPins = thePins ?? SkippedPins;
        var aWrong = new List<string>();
        foreach ((string aReason, int aCount) in theAudit.Skipped)
        {
            int aPinned = aPins.GetValueOrDefault((theAudit.Case, aReason));
            if (aCount > aPinned || aCount < aPinned && theAudit.IsComplete)
            {
                aWrong.Add($"{theAudit.Case}\t{aReason}\t{aCount} (pinned {aPinned})");
            }
        }

        if (theAudit.IsComplete)
        {
            foreach (KeyValuePair<(string Case, string Reason), int> aPin in aPins.Where(p => p.Key.Case == theAudit.Case && !theAudit.Skipped.ContainsKey(p.Key.Reason)))
            {
                aWrong.Add($"{aPin.Key.Case}\t{aPin.Key.Reason}\t0 (pinned {aPin.Value})");
            }
        }

        return aWrong;
    }

    /// <summary>The verdict in words, or null where the ledger covers the audit exactly.</summary>
    /// <param name="theAudit">The audit.</param>
    /// <param name="theLedger">The ledger (<see cref="Ledger"/> by default).</param>
    /// <param name="theGoneCounts">Whether rows not found count (not where the run was stopped part way).</param>
    public static string? Failure(Audit theAudit, IReadOnlyList<Understatement>? theLedger = null, bool theGoneCounts = true)
    {
        (List<Understatement> anUncovered, List<Understatement> aGone) = Judge(theAudit, theLedger, theGoneCounts);
        List<string> aSkips = theLedger is null ? SkipsBeyondPins(theAudit) : [];
        if (anUncovered.Count == 0 && aGone.Count == 0 && aSkips.Count == 0)
        {
            return null;
        }

        var aText = new System.Text.StringBuilder();
        if (anUncovered.Count > 0)
        {
            aText.Append(CultureInfo.InvariantCulture, $"{anUncovered.Count} edge(s) whose tolerances understate their distances from their faces, not in {LedgerName} (or worse than their rows):\n");
            foreach (Understatement u in anUncovered.OrderByDescending(u => u.Ratio).Take(20))
            {
                aText.Append(CultureInfo.InvariantCulture, $"  {u.ToRow()}\t(x{u.Ratio:G4})\n");
            }
        }

        if (aGone.Count > 0)
        {
            aText.Append(CultureInfo.InvariantCulture, $"{aGone.Count} row(s) of {LedgerName} no longer found (the ledger only shrinks: take them out):\n");
            foreach (Understatement r in aGone.Take(20))
            {
                aText.Append(CultureInfo.InvariantCulture, $"  {r.ToRow()}\n");
            }
        }

        if (aSkips.Count > 0)
        {
            aText.Append(CultureInfo.InvariantCulture, $"edges skipped other than {SkippedName} pins (case, reason, count): a figure that fails, throws or finds no curve on a face is no audit:\n");
            foreach (string aSkip in aSkips.Take(20))
            {
                aText.Append(CultureInfo.InvariantCulture, $"  {aSkip}\n");
            }
        }

        return aText.ToString();
    }

    // The middle of the edge's 3D curve, placed
    private static Point3D Middle(in Edge theEdge)
    {
        try
        {
            return theEdge.TryGetCurve(out Curve3D? aCurve, out Interval aRange) && aCurve is not null ? aCurve.Evaluate(aRange.Middle) : default;
        }
        catch (Exception anError) when (anError is not OutOfMemoryException)
        {
            return default;
        }
    }

    // The largest coordinate of the shape's vertices: the numeric floor's scale (Verify takes its bounding box's; the
    // vertices bound it closely and cost little)
    private static double Extent(in Shape theShape)
    {
        double aLargest = 1;
        foreach (Vertex aVertex in theShape.SubShapes<Vertex>())
        {
            Point3D p = aVertex.Point;
            aLargest = Math.Max(aLargest, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
        }

        return aLargest;
    }

    private sealed class PairComparer : IEqualityComparer<(Shape Edge, Shape Face)>
    {
        public static PairComparer Instance { get; } = new();

        public bool Equals((Shape Edge, Shape Face) x, (Shape Edge, Shape Face) y) => x.Edge.IsSame(y.Edge) && x.Face.IsSame(y.Face);

        public int GetHashCode((Shape Edge, Shape Face) obj)
            => HashCode.Combine(ShapeComparer.Same.GetHashCode(obj.Edge), ShapeComparer.Same.GetHashCode(obj.Face));
    }
}
