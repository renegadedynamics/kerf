// Port of: src/FoundationClasses/TKernel/OSD/OSD_Parallel.hxx
// Port of: src/FoundationClasses/TKernel/OSD/OSD_Parallel.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2014-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics.CodeAnalysis;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.ExceptionServices;

namespace Kerf.Engine.Foundation;

/// <summary>
/// The one parallel-loop helper of the port (decision 487): OCCT's <c>OSD_Parallel::For</c> and <c>ForEach</c>, with
/// their <c>isForceSingleThreadExecution</c> flag, over the thread pool.
/// </summary>
/// <remarks>
/// <para>
/// A loop runs as a plain loop, on the calling thread and in order, when the flag is set, when there is one item, when
/// the runtime has no threads (<see cref="HasThreads"/>: single-threaded browser WebAssembly, which Bento.Web is, and
/// WASI), or when the calling thread may not block (a browser's thread serving a synchronous call from JavaScript,
/// decision 2475). Every loop body of the port writes only its own item, so the plain loop gives the parallel loop's
/// result (decision 490).
/// </para>
/// <para>
/// A parallel loop never waits for the thread pool (decisions 2201, 2202). The calling thread takes items itself until none
/// is left, helped by whichever pool threads are free, and then waits only for the items a helper has already taken.
/// <see cref="Parallel"/> isn't used: called from a thread that isn't the pool's, it waits for the pool to start a
/// task it queued, even when no work is left for that task. With the pool busy, a loop of a few microseconds then
/// takes as long as the pool takes to free or add a thread, which can be half a second.
/// </para>
/// <para>
/// An exception thrown by a loop body is rethrown as itself, and items not yet taken are left (decision 431); OCCT's
/// thread pool also rethrows the first failure.
/// </para>
/// <para>
/// Left out: <c>ToUseOcctThreads</c>/<c>SetUseOcctThreads</c> (OCCT's choice between its own thread pool and TBB:
/// the port has one scheduler), OSD_ThreadPool and its <c>Launcher</c>, and the iterator wrappers (a functor is an
/// <see cref="Action{T}"/>).
/// </para>
/// </remarks>
internal static class OsdParallel
{
    /// <summary>
    /// True if the runtime can run threads (decision 2474): always on a desktop or server; in a browser or under WASI,
    /// only in a runtime built with threads (<c>WasmEnableThreads</c>), not in the single-threaded one (Bento.Web's
    /// build). Found once, by <see cref="ThreadSupport"/>.
    /// </summary>
    internal static readonly bool HasThreads = ThreadSupport.Decide(OperatingSystem.IsBrowser() || OperatingSystem.IsWasi(),
                                                                     ThreadSupport.ReadIsMultithreadingSupported,
                                                                     ThreadSupport.ThreadStarts);

    // True in a browser or WASI runtime with threads, where a thread serving JavaScript may be forbidden to block (decision
    // 2475): a loop started there asks first whether its thread may wait for the helpers, and runs on at most
    // ThreadSupport.BrowserMaxDegree threads (decision 2478).
    private static readonly bool WaitsMayBeForbidden = HasThreads && (OperatingSystem.IsBrowser() || OperatingSystem.IsWasi());

    private static readonly AsyncLocal<bool> ForceSerial = new();

    private static readonly AsyncLocal<int> MaxDegree = new();

    /// <summary>
    /// For tests: while set, every loop started from this execution flow runs as a plain loop, as without threads.
    /// The setting flows into tasks started from the flow (it is an <see cref="AsyncLocal{T}"/>), so tests running in
    /// parallel don't affect each other. Dispose the returned scope to restore the previous setting.
    /// </summary>
    internal static IDisposable ForceSerialScope()
    {
        bool previous = ForceSerial.Value;
        ForceSerial.Value = true;
        return new SerialScope(previous);
    }

    /// <summary>
    /// For tests (the determinism harness of decision 580): while set, every parallel loop started from this execution
    /// flow runs on at most <paramref name="maxDegree"/> threads at a time (<see
    /// cref="ParallelOptions.MaxDegreeOfParallelism"/>), so a test can run the same algorithm at several degrees of
    /// parallelism. It flows as <see cref="ForceSerialScope"/> does. Dispose the returned scope to restore the previous
    /// setting.
    /// </summary>
    internal static IDisposable MaxDegreeOfParallelismScope(int maxDegree)
    {
        if (maxDegree < 1)
        {
            throw new KernelArgumentOutOfRangeException(nameof(maxDegree), "The degree of parallelism must be at least 1.");
        }
        int previous = OsdParallel.MaxDegree.Value;
        OsdParallel.MaxDegree.Value = maxDegree;
        return new DegreeScope(previous);
    }

    // The threads a parallel loop may run on at once, the caller among them: the test scope's degree of parallelism, if
    // any, or a thread for each processor; in a browser or WASI runtime with threads, at most BrowserMaxDegree.
    private static int LoopDegree() => ThreadSupport.LoopDegree(MaxDegree.Value, Environment.ProcessorCount, WaitsMayBeForbidden);

    /// <summary>
    /// For tests: the requests for a helper that loops started on this thread have left queued to the pool, which no pool
    /// thread has taken yet. However many loops the thread has run, it is at most one for each loop it is in.
    /// </summary>
    internal static int HelpRequestsWaiting => Ticket.WaitingHere;

    /// <summary>
    /// True if loops started from this execution flow run as plain loops: no threads, a test scope, or a thread that may
    /// not block (a browser's thread serving a synchronous call from JavaScript, decision 2475).
    /// </summary>
    internal static bool IsSerial => ThreadSupport.IsSerial(HasThreads, ForceSerial.Value, WaitsMayBeForbidden,
                                                            ThreadSupport.CurrentThreadMayBlock);

    /// <summary>
    /// The number of logical processors (<see cref="Environment.ProcessorCount"/>), which OSD_ThreadPool's default pool
    /// takes as its number of threads.
    /// </summary>
    /// <remarks>
    /// Several algorithms split their work into this many tasks whatever the mode (BRepExtrema_DistShapeShape,
    /// BRepCheck_Analyzer, GeomLib_CheckCurveOnSurface), and the split can decide the result. So it does not change in a
    /// serial run (<see cref="ForceSerialScope"/>, or a runtime without threads): the serial loop runs the same tasks in
    /// order, and gives the parallel run's result. A single-threaded WebAssembly runtime reports 1 itself.
    /// </remarks>
    internal static int LogicalProcessorCount => Environment.ProcessorCount;

    /// <summary>
    /// <c>for (int i = theBegin; i != theEnd; ++i) theFunctor(i);</c>, the iterations run in parallel unless
    /// <paramref name="isForceSingleThreadExecution"/> is set, the range has one index, or the runtime has no threads.
    /// </summary>
    internal static void For(int begin, int end, Action<int> functor, bool isForceSingleThreadExecution = false)
    {
        int range = end - begin;
        if (isForceSingleThreadExecution || range == 1 || IsSerial)
        {
            for (int it = begin; it < end; ++it)
            {
                functor(it);
            }
        }
        else if (range > 1)
        {
            new Loop(begin, end, functor, LoopDegree()).Run();
        }
    }

    /// <summary>
    /// <c>foreach (T item in theItems) theFunctor(item);</c>, the items processed in parallel unless
    /// <paramref name="isForceSingleThreadExecution"/> is set, <paramref name="nbItems"/> is 1, or the runtime has
    /// no threads. <paramref name="nbItems"/> is the number of items if known (-1 otherwise), as OCCT's hint.
    /// </summary>
    internal static void ForEach<T>(IEnumerable<T> items, Action<T> functor, bool isForceSingleThreadExecution = false,
                                    int nbItems = -1)
    {
        if (isForceSingleThreadExecution || nbItems == 1 || IsSerial)
        {
            foreach (T item in items)
            {
                functor(item);
            }
        }
        else
        {
            // read here, on the calling thread: the loop's threads then share only the list
            IReadOnlyList<T> list = items as IReadOnlyList<T> ?? [.. items];
            if (list.Count == 1)
            {
                functor(list[0]);
            }
            else if (list.Count > 1)
            {
                new Loop(0, list.Count, index => functor(list[index]), LoopDegree()).Run();
            }
        }
    }

    /// <summary>
    /// For tests: runs a parallel loop of <paramref name="count"/> indices on up to <paramref name="degree"/> threads, as
    /// <see cref="For"/> does, and returns it once it has finished, as a ticket no pool thread has taken would hold it.
    /// </summary>
    internal static object RunLoopForTests(int count, int degree, Action<int> body)
    {
        var loop = new Loop(0, count, body, degree);
        loop.Run();
        return loop;
    }

    /// <summary>For tests: whether a loop <see cref="RunLoopForTests"/> returned still holds its caller's execution context.</summary>
    internal static bool LoopHoldsContext(object loop) => ((Loop)loop).HoldsContext;

    /// <summary>
    /// One parallel loop: the indices are taken a chunk at a time by the calling thread and by helpers on the pool's
    /// threads, each helper asking for the next when it starts (so a short loop wakes few threads).
    /// </summary>
    private sealed class Loop
    {
        // chunks for each thread, so that a thread whose items are slow leaves the rest to the others
        private const int ChunksPerThread = 16;

        private readonly int _end;
        private readonly int _chunk;
        private readonly int _maxHelpers;

        // the caller's, for the helpers: it carries the operation's context and the tests' scopes. Null once the loop is
        // over: a ticket no pool thread has taken yet keeps the loop, and the context holds every AsyncLocal of the flow
        // that started it (a Boolean's history log, and through it its operands and their sources' lineages)
        private ExecutionContext? _context;

        // null once the loop is over
        private Action<int>? _body;

        // the next index to take; past _end once none is left, or a body has thrown
        private long _next;

        // helpers asked for so far
        private int _helpers;

        // helpers that have started and not finished: only these are waited for
        private int _running;

        private ExceptionDispatchInfo? _failure;

        internal Loop(int begin, int end, Action<int> body, int degree)
        {
            _next = begin;
            _end = end;
            _body = body;
            int range = end - begin;
            _chunk = Math.Max(1, range / (Math.Max(1, degree) * ChunksPerThread));
            _maxHelpers = Math.Min(degree, (range + _chunk - 1) / _chunk) - 1;
            _context = _maxHelpers > 0 ? ExecutionContext.Capture() : null;
        }

        /// <summary>True once <see cref="Run"/> has finished: a helper has nothing to do for it.</summary>
        internal bool IsOver => Volatile.Read(ref _body) is null;

        /// <summary>For tests: whether the loop still holds its caller's execution context.</summary>
        internal bool HoldsContext => Volatile.Read(ref _context) is not null;

        /// <summary>Runs the loop: returns when every index has been run, or throws what a body threw.</summary>
        internal void Run()
        {
            AskForHelper();
            Work(_body!);
            // the indices are all taken: wait for those a helper is still running, briefly without blocking
            if (Volatile.Read(ref _running) != 0)
            {
                SpinWait spin = new();
                while (!spin.NextSpinWillYield && Volatile.Read(ref _running) != 0)
                {
                    spin.SpinOnce();
                }

                lock (this)
                {
                    while (_running != 0)
                    {
                        Monitor.Wait(this);
                    }
                }
            }

            // a helper that starts from now on finds nothing to take: it mustn't keep the body's data, or the caller's
            // execution context, alive until then. The body first, so a helper that finds the context gone finds it gone too
            Volatile.Write(ref _body, null);
            Volatile.Write(ref _context, null);
            _failure?.Throw();
        }

        private void AskForHelper()
        {
            if (Interlocked.Increment(ref _helpers) <= _maxHelpers)
            {
                Ticket.Offer(this);
            }
        }

        /// <summary>A pool thread's part: it takes indices as the caller does, if any are left.</summary>
        internal void Help()
        {
            if (IsOver)
            {
                return;
            }

            // read once: Run may clear it meanwhile, and a helper that finds it gone finds the body gone and does nothing
            if (Volatile.Read(ref _context) is not { } context)
            {
                HelpInContext();
            }
            else
            {
                ExecutionContext.Run(context, static loop => ((Loop)loop!).HelpInContext(), this);
            }
        }

        private void HelpInContext()
        {
            Interlocked.Increment(ref _running);
            try
            {
                // read after the count: Run clears it only once it has seen no helper running and no index left
                if (Volatile.Read(ref _body) is { } body && Interlocked.Read(ref _next) < _end)
                {
                    AskForHelper();
                    Work(body);
                }
            }
            finally
            {
                if (Interlocked.Decrement(ref _running) == 0)
                {
                    lock (this)
                    {
                        Monitor.PulseAll(this);
                    }
                }
            }
        }

        private void Work(Action<int> body)
        {
            try
            {
                while (true)
                {
                    long first = Interlocked.Add(ref _next, _chunk) - _chunk;
                    if (first >= _end)
                    {
                        return;
                    }

                    int last = (int)Math.Min(first + _chunk, _end);
                    for (int index = (int)first; index < last; ++index)
                    {
                        if (_chunk > 1 && Volatile.Read(ref _failure) is not null)
                        {
                            return;
                        }

                        body(index);
                    }
                }
            }
            catch (Exception failure)
            {
                // the first to fail is the one rethrown; nothing more is taken
                Interlocked.CompareExchange(ref _failure, ExceptionDispatchInfo.Capture(failure), null);
                Interlocked.Exchange(ref _next, long.MaxValue / 2);
            }
        }
    }

    /// <summary>
    /// A loop's request for a helper, queued to the pool. A thread keeps those it has queued that no pool thread has
    /// taken yet, and gives its next loop to one whose own loop is over. So a busy pool is left a request for each loop
    /// the thread is in, not one for every loop it has run meanwhile.
    /// </summary>
    private sealed class Ticket : IThreadPoolWorkItem
    {
        private static readonly object Taken = new();

        [ThreadStatic]
        private static List<Ticket>? s_tWaiting;

        // the loop to help, or taken once a pool thread has it
        private object _loop;

        private Ticket(Loop loop) => _loop = loop;

        /// <summary>The requests this thread has queued that no pool thread has taken yet.</summary>
        internal static int WaitingHere
        {
            get
            {
                int count = 0;
                foreach (Ticket ticket in s_tWaiting ?? [])
                {
                    count += ReferenceEquals(Volatile.Read(ref ticket._loop), Taken) ? 0 : 1;
                }

                return count;
            }
        }

        internal static void Offer(Loop loop)
        {
            List<Ticket> waiting = s_tWaiting ??= [];
            for (int i = waiting.Count - 1; i >= 0; --i)
            {
                object seen = Volatile.Read(ref waiting[i]._loop);
                if (ReferenceEquals(seen, Taken))
                {
                    waiting.RemoveAt(i);
                }
                else if (((Loop)seen).IsOver && ReferenceEquals(Interlocked.CompareExchange(ref waiting[i]._loop, loop, seen), seen))
                {
                    return;
                }
            }

            Ticket ticket = new(loop);
            waiting.Add(ticket);
            // on the calling thread's own queue if it is the pool's: free threads take it from there
            ThreadPool.UnsafeQueueUserWorkItem(ticket, preferLocal: true);
        }

        void IThreadPoolWorkItem.Execute() => (Interlocked.Exchange(ref _loop, Taken) as Loop)?.Help();
    }

    private sealed class SerialScope(bool thePrevious) : IDisposable
    {
        private bool _isDisposed;

        public void Dispose()
        {
            if (!_isDisposed)
            {
                ForceSerial.Value = thePrevious;
                _isDisposed = true;
            }
        }
    }

    private sealed class DegreeScope(int thePrevious) : IDisposable
    {
        private bool _isDisposed;

        public void Dispose()
        {
            if (!_isDisposed)
            {
                MaxDegree.Value = thePrevious;
                _isDisposed = true;
            }
        }
    }
}

/// <summary>
/// How <see cref="OsdParallel"/> finds whether the runtime has threads, and whether the calling thread may block
/// (decisions 2474, 2475). Each answer comes from a function the tests can replace.
/// </summary>
internal static class ThreadSupport
{
    // .NET 11's RuntimeFeature.IsMultithreadingSupported: public static bool, a feature switch of this name
    private const string MultithreadingProperty = "IsMultithreadingSupported";

    // the lock a thread's wait of no time is on, its own so that no other thread contends for it
    [ThreadStatic]
    private static object? s_tProbe;

    /// <summary>
    /// True if the runtime has threads: always outside a browser and WASI (neither function is called); there,
    /// <paramref name="isMultithreadingSupported"/>'s answer if it has one (.NET 11), or else whether a thread starts.
    /// </summary>
    internal static bool Decide(bool isBrowserOrWasi, Func<bool?> isMultithreadingSupported, Func<bool> threadStarts) =>
        !isBrowserOrWasi || (isMultithreadingSupported() ?? threadStarts());

    /// <summary>
    /// The most threads a parallel loop runs on in a browser or WASI runtime with threads, the caller among them (decision
    /// 2478). Provisional: measured interpreted in Chrome, four kept most of the mesh's gain and left the Boolean level with
    /// a serial run after its first, where a thread for each processor (24) slowed the Boolean; to be tuned once AOT with
    /// threads is measured.
    /// </summary>
    internal const int BrowserMaxDegree = 4;

    /// <summary>
    /// The threads a parallel loop may run on: <paramref name="scopeDegree"/> if a test set one (above 0), or else
    /// <paramref name="processorCount"/>; capped at <see cref="BrowserMaxDegree"/> only in a browser or WASI runtime with
    /// threads (<paramref name="isBrowserWithThreads"/>), so a desktop's degree is as it was.
    /// </summary>
    internal static int LoopDegree(int scopeDegree, int processorCount, bool isBrowserWithThreads)
    {
        int degree = scopeDegree > 0 ? scopeDegree : processorCount;
        return isBrowserWithThreads ? Math.Min(degree, BrowserMaxDegree) : degree;
    }

    /// <summary>
    /// True if a loop runs as a plain loop: no threads, a test's scope, or (only where waits may be forbidden: a browser
    /// or WASI runtime with threads) a thread that may not block, as <paramref name="currentThreadMayBlock"/> answers.
    /// </summary>
    internal static bool IsSerial(bool hasThreads, bool forceSerial, bool waitsMayBeForbidden, Func<bool> currentThreadMayBlock) =>
        !hasThreads || forceSerial || (waitsMayBeForbidden && !currentThreadMayBlock());

    /// <summary>
    /// The running runtime's <c>RuntimeFeature.IsMultithreadingSupported</c> (.NET 11 and later), or null where it has
    /// none (.NET 10). Kerf builds for .NET 10, so the property is found at run time. A trimmed application keeps it: the
    /// trimmer sees <see cref="Type.GetProperty(string, BindingFlags)"/> with a constant name on a known type and keeps
    /// what it names, and <see cref="DynamicDependencyAttribute"/> keeps the type's public properties as well.
    /// </summary>
    [DynamicDependency(DynamicallyAccessedMemberTypes.PublicProperties, typeof(RuntimeFeature))]
    internal static bool? ReadIsMultithreadingSupported() =>
        typeof(RuntimeFeature).GetProperty(MultithreadingProperty, BindingFlags.Public | BindingFlags.Static)?.GetValue(null) as bool?;

    /// <summary>
    /// True if a thread starts: false where starting one throws <see cref="PlatformNotSupportedException"/>, as in .NET
    /// 10's single-threaded WebAssembly runtime. The thread does nothing and isn't waited for.
    /// </summary>
    internal static bool ThreadStarts() => Succeeds(static () => new Thread(static () => { }) { IsBackground = true }.Start());

    /// <summary>
    /// True if the calling thread may block. In a browser runtime with threads, the runtime marks a thread on which a
    /// blocking wait throws <see cref="PlatformNotSupportedException"/> (<c>jsThreadBlockingMode</c>
    /// <c>ThrowWhenBlockingWait</c>) or warns (<c>WarnWhenBlockingWait</c>): the thread serving a synchronous call from
    /// JavaScript, for the length of the call. The marks are two <see cref="ThreadStaticAttribute"/> fields of
    /// <see cref="Thread"/>, internal to the runtime, the same in .NET 10 and 11. A runtime without them is asked with a
    /// wait of no time on a lock of the thread's own, which throws on a marked thread in .NET 10 but not in .NET 11
    /// (where a wait that can last, a contended lock and <see cref="Thread.Join()"/> throw), hence the marks first.
    /// </summary>
    internal static bool CurrentThreadMayBlock() => MayBlock(JSInteropMarks.Read(), ZeroWaitSucceeds);

    /// <summary>
    /// True if the thread may block: not if it is marked (<paramref name="isMarked"/> true); if the runtime's marks weren't
    /// found (null), as <paramref name="zeroWaitSucceeds"/> answers.
    /// </summary>
    internal static bool MayBlock(bool? isMarked, Func<bool> zeroWaitSucceeds) => isMarked is { } marked ? !marked : zeroWaitSucceeds();

    private static bool ZeroWaitSucceeds() => Succeeds(static () =>
    {
        object probe = s_tProbe ??= new object();
        lock (probe)
        {
            Monitor.Wait(probe, 0);
        }
    });

    /// <summary>
    /// The runtime's marks on a thread that may not block, found on first use (only in a browser runtime with threads). A
    /// trimmed application keeps them: the trimmer sees <see cref="Type.GetField(string, BindingFlags)"/> with a constant
    /// name on a known type and keeps the field it names, where the runtime has it.
    /// </summary>
    private static class JSInteropMarks
    {
        private const BindingFlags AnyStatic = BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic;

        private static readonly FieldInfo? Throws = typeof(Thread).GetField("ThrowOnBlockingWaitOnJSInteropThread", AnyStatic);

        private static readonly FieldInfo? Warns = typeof(Thread).GetField("WarnOnBlockingWaitOnJSInteropThread", AnyStatic);

        /// <summary>True if the calling thread is marked, false if not, null if the runtime has neither mark.</summary>
        internal static bool? Read() =>
            Throws is null && Warns is null ? null : Throws?.GetValue(null) is true || Warns?.GetValue(null) is true;
    }

    /// <summary>True if <paramref name="action"/> runs without throwing <see cref="PlatformNotSupportedException"/>.</summary>
    internal static bool Succeeds(Action action)
    {
        try
        {
            action();
            return true;
        }
        catch (PlatformNotSupportedException)
        {
            return false;
        }
    }
}
