using System.Collections.Immutable;
using System.Diagnostics;

namespace Kerf.Modeling;

/// <summary>
/// The warnings of the step that made an object, and of the steps before it, by the objects that step took in
/// (<see cref="ModelShape.WarningHistory"/>): a tree, each step's warnings once, shared between the objects made from it.
/// </summary>
/// <remarks>
/// <para>
/// A step's warnings are those raised while it ran: a Boolean retried with a fuzzy value, an offset that left a face out,
/// a mesh further from the surface than its deflection. Where the step's operation returns a <see cref="Result{T}"/>, they
/// are that result's warnings too, the same diagnostics in the same order (<see cref="Own"/>), so a caller who reads the
/// result meets each once.
/// </para>
/// <para>
/// <see cref="Inputs"/> are the histories of the objects the step took in (its history, not its topology: the shapes a
/// Boolean was given, the part a fillet rounded), each with its own step's warnings and its inputs' in turn. An input that
/// warned of nothing, and none of whose inputs did, is left out, so the tree holds only steps that warned and the steps
/// between them.
/// </para>
/// <para>
/// A warning names the sub-shapes it concerns (<c>Diagnostic.Shapes</c>) as they were when it was raised: one named
/// by an earlier step's warning may no longer be in the object (a face cut away later). The history holds those sub-shapes,
/// but no input object: an object doesn't keep its inputs' geometry alive, only the sub-shapes their warnings name.
/// </para>
/// <para>Immutable, and safe to share between threads.</para>
/// </remarks>
public sealed class WarningHistory
{
    /// <summary>The history of an object no step warned of: no warnings, no inputs.</summary>
    public static WarningHistory None { get; } = new([], []);

    private WarningHistory(ImmutableArray<Diagnostic> own, ImmutableArray<WarningHistory> inputs)
    {
        Own = own;
        Inputs = inputs;
    }

    /// <summary>
    /// The warnings of the step that made the object, in the order raised, each a <see cref="Diagnostic"/> of
    /// <see cref="Severity.Warning"/>, or <see cref="Severity.Info"/> for one that needs no attention, with its code, words
    /// and shapes: the warnings of that step's result, where it returned one.
    /// </summary>
    /// <remarks>
    /// Each is the same <see cref="Diagnostic"/> instance wherever it is carried (decision 3372): the result's, this
    /// history's, and every later object's <see cref="ModelShape.Warnings"/> that holds this history, so a caller may tell
    /// "the same warning" by reference. A later step that raises a warning alike to one it carries raises its own, a new
    /// instance.
    /// </remarks>
    public ImmutableArray<Diagnostic> Own { get; }

    /// <summary>The histories of the objects the step took in that warned, or whose inputs did, in the order taken in.</summary>
    public ImmutableArray<WarningHistory> Inputs { get; }

    /// <summary>
    /// Every warning in the tree, earlier steps' first (each input's before the step's own), each step once and each warning
    /// once however many ways it is reached: an object used twice, or a step two inputs share.
    /// </summary>
    internal ImmutableArray<Diagnostic> All()
    {
        if (Inputs.IsEmpty)
            return Own;
        var steps = new HashSet<WarningHistory>(ReferenceEqualityComparer.Instance);
        var seen = new HashSet<Diagnostic>(ReferenceEqualityComparer.Instance);
        var all = ImmutableArray.CreateBuilder<Diagnostic>();
        // Iterative, so a history thousands of steps deep doesn't take the stack
        var stack = new Stack<(WarningHistory Step, bool Expanded)>();
        stack.Push((this, false));
        while (stack.Count > 0)
        {
            var (step, expanded) = stack.Pop();
            if (expanded)
            {
                foreach (var warning in step.Own)
                    if (seen.Add(warning))
                        all.Add(warning);
                continue;
            }
            if (!steps.Add(step))
                continue;
            stack.Push((step, true));
            for (int i = step.Inputs.Length - 1; i >= 0; i--)
                stack.Push((step.Inputs[i], false));
        }
        return all.ToImmutable();
    }

    /// <summary>
    /// The history of a step that raised <paramref name="own"/> and took in <paramref name="inputs"/>: null where none of them
    /// warned, so a chain of steps that warn of nothing stores nothing; otherwise a step of its own, whose <see cref="Own"/>
    /// is what it raised, nothing where it raised nothing (its inputs' warnings are its inputs', never repeated as its own).
    /// An input whose own warnings this step raised too (an operation inside this one, whose warnings are this one's), or
    /// that raised none itself (a quiet step's record), is passed through to its inputs, so each warning is one step's and
    /// quiet steps in a row don't nest.
    /// </summary>
    /// <param name="own">The step's warnings, alike ones merged (<see cref="WarningLog.Collector.Raised"/>).</param>
    /// <param name="inputs">The histories of the objects it took in.</param>
    /// <param name="met">Every warning the step met, as raised and as merged (<see cref="WarningLog.Collector.Met"/>): an
    /// input whose warnings are among them is passed through, though they were merged into others of <paramref name="own"/>.
    /// Null, <paramref name="own"/>.</param>
    internal static WarningHistory? Of(IReadOnlyList<Diagnostic> own, IEnumerable<WarningHistory?> inputs, IReadOnlyCollection<Diagnostic>? met = null)
    {
        var mine = new HashSet<Diagnostic>(met ?? own, ReferenceEqualityComparer.Instance);
        var kept = new List<WarningHistory>();
        var seen = new HashSet<WarningHistory>(ReferenceEqualityComparer.Instance);
        var pending = new Stack<WarningHistory>(inputs.OfType<WarningHistory>().Reverse());
        while (pending.Count > 0)
        {
            var input = pending.Pop();
            if (!seen.Add(input) || ReferenceEquals(input, None))
                continue;
            if (input.Own.All(mine.Contains))
            {
                for (int i = input.Inputs.Length - 1; i >= 0; i--)
                    pending.Push(input.Inputs[i]);
                continue;
            }
            kept.Add(input);
        }
        if (own.Count == 0 && kept.Count == 0)
            return null;
        return new WarningHistory([.. own], [.. kept]);
    }
}

/// <summary>
/// A step, as the assurances it makes remember it (decision 3430): whether an object a step returns was made by a step
/// inside it (<see cref="IsWithin"/>) or taken in.
/// </summary>
internal sealed class StepToken(StepToken? parent)
{
    internal StepToken? Parent { get; } = parent;

    /// <summary>Whether this is <paramref name="step"/> or a step inside it.</summary>
    internal bool IsWithin(StepToken step)
    {
        for (var t = this; t is not null; t = t.Parent)
            if (ReferenceEquals(t, step))
                return true;
        return false;
    }
}

/// <summary>
/// Where the layer's warnings go as they are raised: to the step running, which puts them on what it makes
/// (<see cref="ModelShape.WarningHistory"/>) and, where it returns a <see cref="Result{T}"/>, on that result. A step's
/// collector follows its thread and async flow, so steps running at once on other threads keep their own.
/// </summary>
/// <remarks>
/// <para>
/// Each step that makes something a warning can be carried on opens one (<see cref="Open"/>): an operation returning a
/// result (<see cref="Failures.Try{T}"/>), an object's constructor, a shorthand making an object (an operator, a
/// <c>Scaled</c>). A step inside another hands its warnings on to it when it ends, as the outer step used what it made.
/// </para>
/// <para>
/// <b>A warning with nowhere to go fails.</b> A member whose value can't carry a warning (a measure, a point, a kernel
/// shape, a selection) isn't a step: a warning raised in it, outside any step, is thrown as the failure it would otherwise
/// hide, a <see cref="ModelingException"/> whose error has the warning's code, words and shapes (decision 3031). It is
/// never only written to the trace.
/// </para>
/// </remarks>
internal static class WarningLog
{
    private static readonly AsyncLocal<Collector?> Current = new();

    /// <summary>A collector for the step starting here, inside the one running, if any, until disposed.</summary>
    internal static Collector Open() => Current.Value = new Collector(Collector.Live(Current.Value), handOn: true);

    /// <summary>
    /// A collector for work whose warnings are deliberately not the step's: a trial whose result only decides what the step
    /// does next (the shell's check that a solid is the taper it looks like), the work it chooses saying its own. Each use
    /// says why.
    /// </summary>
    internal static Collector Trying() => Current.Value = new Collector(Collector.Live(Current.Value), handOn: false);

    /// <summary>
    /// As <see cref="Trying"/>, for a trial of the running step's whole work: where it stands (<see cref="Collector.Stands"/>), what it
    /// stated of what it made is the step's too, as in a frame (<see cref="OpenIn"/>).
    /// </summary>
    internal static Collector TryingAll() => Current.Value = new Collector(Collector.Live(Current.Value), handOn: false) { IsPart = true };

    /// <summary>
    /// A collector for work in <paramref name="frame"/> (<c>InFrame</c>), part of the step running: what it is told is handed
    /// on to that step when it ends, the shapes named where they are outside the frame. Null where no step is running, when a
    /// warning is thrown where it is raised, as anywhere.
    /// </summary>
    internal static Collector? OpenIn(Kerf.Construction.LocalFrame frame) =>
        Collector.Live(Current.Value) is { } step ? Current.Value = new Collector(step, handOn: true) { Frame = frame } : null;

    /// <summary>
    /// Raises <paramref name="warning"/> (a warning, whatever severity the diagnostic it came from had) for the step
    /// running; with none, throws it as a failure (decision 3031).
    /// </summary>
    /// <exception cref="ModelingException">No step is running to carry it.</exception>
    /// <remarks>
    /// An info (<see cref="Severity.Info"/>) is raised as it is, and carried as a warning is; with no step running it is
    /// written to the trace alone, never thrown: it needs no attention, so the figure it goes with isn't wrong without it
    /// (decision 3371).
    /// </remarks>
    internal static void Raise(Diagnostic warning)
    {
        if (warning.IsError)
            warning = warning with { Severity = Severity.Warning };
        if (warning.Severity == Severity.Info)
            Trace.TraceInformation(warning.Message);
        else
            Trace.TraceWarning(warning.Message);
        if (Collector.Live(Current.Value) is not { } step || !step.Add(warning))
        {
            if (warning.Severity == Severity.Info)
                return;
            throw NotCarried(warning);
        }
    }

    /// <summary>
    /// Whether any of <paramref name="raised"/> needs attention: a warning, not an info. Only those make a value that can't
    /// carry them a failure (decisions 3031 and 3371).
    /// </summary>
    internal static bool NeedAttention(IReadOnlyList<Diagnostic> raised) => raised.Any(d => d.Severity != Severity.Info);

    /// <summary>As <see cref="Raise(Diagnostic)"/>, a warning of <paramref name="code"/> with <paramref name="message"/>.</summary>
    internal static void Raise(DiagnosticCode code, string message) => Raise(Diagnostic.Warning(code, message));

    /// <summary>
    /// Notes that the step running took in an object with <paramref name="history"/>, so what the step makes carries it among
    /// its inputs: called as an object's shape is read.
    /// </summary>
    internal static void Read(WarningHistory history)
    {
        if (Collector.Live(Current.Value) is { } step)
            step.AddInput(history);
    }

    /// <summary>
    /// Notes that the step running took in an object whose assurance is <paramref name="assurance"/>, so what the step makes
    /// counts it among its inputs' (decision 3430): called as an object's shape is read.
    /// </summary>
    internal static void ReadAssurance(ShapeAssurance assurance)
    {
        if (Collector.Live(Current.Value) is { } step)
            step.AddAssuranceInput(assurance);
    }

    /// <summary>
    /// States something about the shape the innermost step running makes (<see cref="Assured"/>, decision 3430); lost where
    /// no step runs.
    /// </summary>
    internal static void State(Action<AssuranceStatements> statement)
    {
        if (Collector.Live(Current.Value) is { } step)
            step.State(statement);
    }

    /// <summary>
    /// The refusal of <paramref name="made"/> where the assurance options in force require more than its class, or null:
    /// asked as a step ends, of the outermost step only (decision 3430).
    /// </summary>
    internal static Diagnostic? RequiredRefusal(object? made) =>
        Collector.Live(Current.Value) is null ? AssuranceOptions.Refusal(made) : null;

    /// <summary>
    /// Notes that the step running took in <paramref name="tagged"/>, an object with tags or made from tagged ones, so what
    /// the step makes knows it (decision 3402): called as its shape is read.
    /// </summary>
    internal static void ReadTagged(ModelShape tagged)
    {
        if (Collector.Live(Current.Value) is { } step)
            step.AddTagged(tagged);
    }

    /// <summary>
    /// Notes that the step running took in an object holding <paramref name="shape"/>, made within the step <paramref name="madeIn"/> or
    /// outside any (null): the general checks compare what a step gives with what it was given (<see cref="GeneralChecks"/>).
    /// </summary>
    internal static void ReadShape(Shape shape, Place madeIn)
    {
        if (Collector.Live(Current.Value) is { } step)
            step.AddInputShape(shape, madeIn.Step);
    }

    /// <summary>
    /// Notes a kernel shape the step running was given: only the outermost step's are its caller's, as one given to a step
    /// inside it may have been made on the way.
    /// </summary>
    internal static void ReadKernelShape(Shape shape)
    {
        if (Collector.Live(Current.Value) is { } step && Collector.Live(step.Parent) is null)
            step.AddInputShape(shape, null);
    }

    /// <summary>
    /// The failure for a warning raised where nothing carries it: an error with the warning's code, words and shapes, so the
    /// figure or shape it qualifies is never given without it.
    /// </summary>
    internal static ModelingException NotCarried(Diagnostic warning) => NotCarried([warning]);

    /// <summary>As <see cref="NotCarried(Diagnostic)"/>, for every warning a member raised: each an error, any info left out.</summary>
    /// <remarks>Infos alone are never a failure (decision 3371): each caller asks <see cref="NeedAttention"/> first, and a
    /// call with none that needs it is Kerf's bug, said as one rather than made a failure with no error.</remarks>
    internal static ModelingException NotCarried(IReadOnlyList<Diagnostic> warnings)
    {
        ImmutableArray<Diagnostic> errors = [.. warnings.Where(w => w.Severity != Severity.Info).Select(w => w with { Severity = Severity.Error })];
        return errors.IsEmpty
            ? throw new LayerFaultException("Only infos were raised, and an info is never a failure: nothing to say as one.")
            : Failures.Failed(errors);
    }

    /// <summary>
    /// How the step running makes its shape can't give any fault the general checks look for (kernel decision 88207), so they aren't
    /// needed: <paramref name="reason"/> is the argument, which must hold for every shape it is said of, from the inputs alone.
    /// A record of trials without a fault isn't one. Said by the step that makes the shape, once nothing more is done to it.
    /// </summary>
    /// <param name="reason">The argument, in words that follow "because".</param>
    /// <param name="least">The least of the sizes the shape is built to: a scale may take it past those the argument holds at.</param>
    /// <param name="most">The most of them.</param>
    internal static void ByConstruction(string reason, double least, double most) => State(s => s.ByConstruction = new(reason, least, most));

    /// <summary>
    /// As <see cref="ByConstruction"/>, but only that no two faces of a body can go through each other: the other general checks are made.
    /// </summary>
    internal static void CannotCross(string reason, double least, double most) => State(s => s.CannotCross = new(reason, least, most));

    /// <summary>
    /// The step running asked itself whether two faces of a solid it made cross, and none do (<paramref name="passed"/>): where what it gives
    /// has the very same faces, the outermost step needn't ask again.
    /// </summary>
    internal static void AskedCrossing(Shape solid, Kerf.Healing.GeneralCheck passed) => State(s => s.Uncrossed.Add((solid, passed)));

    /// <summary>The step an object was made in, null outside any.</summary>
    internal readonly record struct Place(StepToken? Step);

    /// <summary>Where an object made now is made.</summary>
    internal static Place Here => new(CurrentToken);

    /// <summary>
    /// Makes the general checks (<see cref="GeneralChecks"/>) of what the outermost step made, <paramref name="shape"/>, once that step has
    /// ended: what they found is <paramref name="log"/>'s, its warnings among the step's own. Nothing is asked of a step inside another,
    /// whose result is only on the way, nor of one that only keeps its input's geometry, whose object keeps what is known
    /// of it (kernel decision 88203). <paramref name="held"/> is what the object made says of itself already, null for none.
    /// </summary>
    internal static void CheckResult(Shape shape, Collector log, ShapeAssurance? held = null)
    {
        if (IsCarried)
            log.General = GeneralChecks.OnTheWay(shape, log);
        if (IsCarried || log.Stated is { OnlyKeeps: true })
            return;
        var found = GeneralChecks.Of(shape, log, held);
        log.General = found;
        foreach (var warning in found.Warnings)
            log.AddAtEnd(warning);
    }

    /// <summary>The step running's token, or null where none runs.</summary>
    internal static StepToken? CurrentToken => Collector.Live(Current.Value)?.Token;

    /// <summary>Whether a step is running to carry a warning raised now.</summary>
    internal static bool IsCarried => Collector.Live(Current.Value) is not null;

    private static void Ended(Collector collector)
    {
        if (ReferenceEquals(Current.Value, collector))
            Current.Value = Collector.Live(collector.Parent);
    }

    /// <summary>The warnings a step raised, and the histories of the objects it took in, until it ends.</summary>
    internal sealed class Collector : IDisposable
    {
        private readonly List<Diagnostic> _raised = [];
        // Every warning added, as given, and each made by merging: what the step's warnings stand for
        private readonly HashSet<Diagnostic> _met = new(ReferenceEqualityComparer.Instance);
        private readonly List<WarningHistory> _inputs = [];
        // The tagged objects taken in, each once (by reference)
        private List<ModelShape>? _tagged;
        // What the step stated about what it makes, and the assurances of the objects it took in, each once (decision 3430)
        private AssuranceStatements? _stated;
        private List<ShapeAssurance>? _assuranceInputs;
        private HashSet<ShapeAssurance>? _assuranceSeen;
        // The shapes of the objects taken in, each once, with the step each object was made in
        private Dictionary<Shape, StepToken?>? _shapes;
        private bool _handOn;
        // A trial kept (Stands): its warnings must reach a step round it
        private bool _stands;
        // Set under the lock, so nothing is added once Dispose has returned
        private volatile bool _ended;

        internal Collector(Collector? parent, bool handOn)
        {
            Parent = parent;
            _handOn = handOn;
            Token = new StepToken(parent?.Token);
        }

        internal Collector? Parent { get; }

        /// <summary>The frame the work runs in, for a part of a step that runs in one; null otherwise.</summary>
        internal Kerf.Construction.LocalFrame? Frame { get; init; }

        /// <summary>Whether it is a trial of the whole work of the step round it (<see cref="TryingAll"/>).</summary>
        internal bool IsPart { get; init; }

        /// <summary>This step among the steps round it, kept by the assurances it makes (decision 3430), small and holding nothing else.</summary>
        internal StepToken Token { get; }

        /// <summary>The innermost collector from <paramref name="collector"/> out that hasn't ended.</summary>
        internal static Collector? Live(Collector? collector)
        {
            while (collector is { _ended: true })
                collector = collector.Parent;
            return collector;
        }

        /// <summary>
        /// The warnings raised so far, in the order first raised, each once: warnings alike (<see cref="Alike"/>) raised
        /// again are merged into the first, counted (<see cref="Diagnostic.Count"/>) and naming every sub-shape any of them
        /// named, in the order first named (the owner's ruling on review 1's finding 8).
        /// </summary>
        internal IReadOnlyList<Diagnostic> Raised
        {
            get
            {
                lock (_raised)
                    return [.. _raised];
            }
        }

        /// <summary>The histories of the objects taken in so far, each once.</summary>
        internal IReadOnlyList<WarningHistory> Inputs
        {
            get
            {
                lock (_raised)
                    return [.. _inputs];
            }
        }

        // Tasks started in the step may warn from several threads at once; an ended collector takes nothing
        internal bool Add(Diagnostic warning)
        {
            lock (_raised)
            {
                if (_ended)
                    return false;
                if (!_met.Add(warning))
                    return true;
                int i = _raised.FindIndex(r => Alike(r, warning));
                if (i < 0)
                {
                    _raised.Add(warning);
                    return true;
                }
                var merged = Merged(_raised[i], warning);
                _raised[i] = merged;
                _met.Add(merged);
                return true;
            }
        }

        /// <summary>Puts one warning in the place of all raised of a code; where there are none, does nothing.</summary>
        internal void Replace(DiagnosticCode code, Func<Diagnostic> with)
        {
            lock (_raised)
            {
                int i = _raised.FindIndex(r => r.Code == code);
                if (i < 0)
                    return;
                var one = with();
                _met.RemoveWhere(r => r.Code == code);
                _met.Add(one);
                _raised[i] = one;
                _raised.RemoveAll(r => r.Code == code && !ReferenceEquals(r, one));
            }
        }

        /// <summary>
        /// Adds a warning about what the step made, found as the step was ended: only its caller's to read, as no step is
        /// round it to take it.
        /// </summary>
        internal void AddAtEnd(Diagnostic warning)
        {
            Trace.TraceWarning(warning.Message);
            lock (_raised)
            {
                _met.Add(warning);
                _raised.Add(warning);
            }
        }

        /// <summary>Every warning the step met, as raised and as merged: those its <see cref="Raised"/> stand for.</summary>
        internal IReadOnlyCollection<Diagnostic> Met
        {
            get
            {
                lock (_raised)
                    return [.. _met];
            }
        }

        /// <summary>
        /// Whether two warnings are alike, one warning said twice: the same severity, code, words, ids and values, whatever
        /// sub-shapes each names.
        /// </summary>
        internal static bool Alike(Diagnostic a, Diagnostic b) =>
            a.Severity == b.Severity && a.Code == b.Code && a.Message == b.Message
            && a.Ids.SequenceEqual(b.Ids, StringComparer.Ordinal) && a.Values.SequenceEqual(b.Values);

        // The first, counted with the second, naming its sub-shapes and then those of the second it didn't
        private static Diagnostic Merged(Diagnostic first, Diagnostic again)
        {
            var shapes = new List<Shape>(first.Shapes);
            foreach (var shape in again.Shapes)
                if (!shapes.Any(s => s.IsSame(shape)))
                    shapes.Add(shape);
            return (first with { Count = first.Count + again.Count }).WithShapes(shapes);
        }

        /// <summary>
        /// A trial (<see cref="WarningLog.Trying"/>) whose result the step keeps after all: what it collected is handed on
        /// as any step's is, once it ends (the exact-pairing loft's first try, decision 3051). With no step round it to
        /// take them, its warnings are thrown as failures as it ends, as raising them there would have been (decision 3031).
        /// </summary>
        internal void Stands()
        {
            lock (_raised)
                _handOn = _stands = true;
        }

        /// <summary>The objects with tags, or made from tagged ones, taken in so far, each once.</summary>
        internal IReadOnlyList<ModelShape> Tagged
        {
            get
            {
                lock (_raised)
                    return _tagged is null ? [] : [.. _tagged];
            }
        }

        /// <summary>What the step stated so far (a copy), or null where it stated nothing.</summary>
        internal AssuranceStatements? Stated
        {
            get
            {
                lock (_raised)
                    return _stated?.Copy();
            }
        }

        /// <summary>The assurances of the objects taken in so far, each once, in the order taken in.</summary>
        internal IReadOnlyList<ShapeAssurance> AssuranceInputs
        {
            get
            {
                lock (_raised)
                    return _assuranceInputs is null ? [] : [.. _assuranceInputs];
            }
        }

        internal void State(Action<AssuranceStatements> statement)
        {
            lock (_raised)
                if (!_ended)
                    statement(_stated ??= new AssuranceStatements());
        }

        internal void AddAssuranceInput(ShapeAssurance assurance)
        {
            lock (_raised)
                if (!_ended && (_assuranceSeen ??= new(ReferenceEqualityComparer.Instance)).Add(assurance))
                    (_assuranceInputs ??= []).Add(assurance);
        }

        /// <summary>The shapes taken in so far that were made before the step, each once.</summary>
        internal IReadOnlyList<Shape> InputShapes
        {
            get
            {
                lock (_raised)
                    return _shapes is null ? [] : [.. _shapes.Keys];
            }
        }

        internal void AddInputShape(Shape shape, StepToken? madeIn)
        {
            if (shape.IsDefault || madeIn?.IsWithin(Token) == true)
                return;
            lock (_raised)
                if (!_ended)
                    (_shapes ??= new(ShapeComparer.Same)).TryAdd(shape, madeIn);
        }

        /// <summary>What the general checks found of the step's result, made as the step ended; null where they weren't made.</summary>
        internal GeneralChecks.Verdict? General { get; set; }

        /// <summary>What the general checks refuse the step's result for, with the result; null for none.</summary>
        internal (Shape Shape, Diagnostic Error)? Refusal => General is { Refusal: { } error } found ? (found.Shape, error) : null;

        internal void AddTagged(ModelShape tagged)
        {
            lock (_raised)
                if (!_ended && !(_tagged ??= []).Contains(tagged, ReferenceEqualityComparer.Instance))
                    _tagged.Add(tagged);
        }

        internal void AddInput(WarningHistory history)
        {
            lock (_raised)
                if (!_ended && !_inputs.Contains(history, ReferenceEqualityComparer.Instance))
                    _inputs.Add(history);
        }

        /// <summary>
        /// Ends the step, wherever it is disposed, handing what it collected on to the step round it, if any (a trial hands on
        /// nothing). Later warnings go to the steps round it.
        /// </summary>
        public void Dispose()
        {
            List<Diagnostic> raised;
            List<WarningHistory> inputs;
            List<ModelShape>? tagged;
            List<ShapeAssurance>? assurances;
            AssuranceStatements? stated;
            KeyValuePair<Shape, StepToken?>[] shapes;
            lock (_raised)
            {
                if (_ended)
                    return;
                _ended = true;
                raised = [.. _raised];
                inputs = [.. _inputs];
                tagged = _tagged is null ? null : [.. _tagged];
                assurances = _assuranceInputs is null ? null : [.. _assuranceInputs];
                stated = _stated;
                shapes = _shapes is null ? [] : [.. _shapes];
            }
            Ended(this);
            if (Frame is { } frame)
            {
                // A part of the step round it, not a step inside it: what it stated is that step's object's
                raised = [.. raised.Select(w => w.Relocated(new(frame, Out: true)))];
                if (stated is not null)
                    Live(Parent)?.State(s => s.Add(stated.Moved(new(frame, Out: true))));
            }
            else if (IsPart && _handOn && stated is not null)
            {
                Live(Parent)?.State(s => s.Add(stated));
            }
            if (_stands && NeedAttention(raised) && Live(Parent) is null)
                throw WarningLog.NotCarried(raised);
            if (_handOn && Live(Parent) is { } outer)
            {
                foreach (var warning in raised)
                    outer.Add(warning);
                foreach (var input in inputs)
                    outer.AddInput(input);
                // The objects taken in are the outer step's too; what this step stated is its own object's, not handed on
                foreach (var assurance in assurances ?? [])
                    outer.AddAssuranceInput(assurance);
                foreach (var (shape, madeIn) in shapes)
                    outer.AddInputShape(shape, madeIn);
            }
            // Tagged objects are handed on even from a trial: what the step makes may come of them, and saying so can only
            // refuse a tag, never give a wrong one
            if (tagged is not null && Live(Parent) is { } around)
                foreach (var t in tagged)
                    around.AddTagged(t);
        }
    }
}
