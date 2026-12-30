// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Reflection;
using System.Reflection.Metadata;
using System.Reflection.Metadata.Ecma335;
using System.Reflection.PortableExecutable;

namespace Kerf.Tests;

/// <summary>
/// Which of the engine's expected failures can escape each method of the kernel's four assemblies (unit A1b-K, decision
/// 3010): a call graph read from their IL, metadata only, with each method's catch regions and filters.
/// </summary>
/// <remarks>
/// <para>
/// <b>What it tracks.</b> The four exceptions that carry their diagnostic (<c>UnconfirmedMeasureException</c>,
/// <c>UndecidedPointException</c>, <c>UnwatchedFitException</c>, <c>LengthPastEndException</c>) and <c>BoxUnknownException</c>,
/// thrown where a <c>throw</c> follows their construction, a call of a method that returns one, or the load of a local of
/// that type (<c>throw undecided;</c>).
/// </para>
/// <para>
/// <b>How it reads catches.</b> A typed catch catches what derives from its type; a filter catches the types it tests
/// (<c>isinst</c>), looking one level into a predicate it calls (<c>ExpectedFailures.Is</c>), and all four where it calls
/// <c>IsKernelFailure</c>; a handler that rethrows catches nothing. Where a method opens an <c>InexactFits</c> scope
/// (<c>Watch</c>, <c>WatchIsolated</c>), a fit can't throw <c>UnwatchedFitException</c> from the call to the scope's <c>Dispose</c>: that span
/// catches it, and only that span, so code before the scope opens or after it ends is read as unwatched (review 1 of A1b-K).
/// <c>Watched(lambda)</c> needs nothing of its own: its catch and scope are where it runs the lambda.
/// </para>
/// <para>
/// <b>Delegates.</b> A lambda or local function made in a method counts as called there, and what escapes it is caught
/// where the method that takes it runs it: inside a catch of that method's, or handed on (wrapped in a lambda of its own, or
/// as it is) to one that runs it inside one, to five levels.
/// </para>
/// <para>
/// <b>Its limits.</b> A filter is read as catching every type it tests with <c>isinst</c>, so <c>when (e is not X)</c> reads as
/// catching <c>X</c>, and a typed catch's filter as catching all its type whatever the condition. A lambda counts as caught where
/// any method it is handed to that takes a delegate runs delegates inside a catch, not only the one it is given to. A virtual or
/// interface call reaches the method named only, not its overrides: following every override
/// reaches nearly everything through <c>Geometry3D.Copy</c> and the like, whose receivers can't be those types. Where a
/// public member's expected failure could only come through an override, this doesn't see it; the runtime sweeps
/// (<c>InexactFitScopeSweepTests</c>, <c>ExpectedFailureFormsTests</c>) cover what they call.
/// </para>
/// </remarks>
internal sealed class ExpectedFailureEscapes
{
    public const string Unconfirmed = "Kerf.Engine.Foundation.UnconfirmedMeasureException";
    public const string Undecided = "Kerf.Engine.Foundation.UndecidedPointException";
    public const string Unwatched = "Kerf.Engine.Foundation.UnwatchedFitException";
    public const string PastEnd = "Kerf.Engine.Foundation.LengthPastEndException";
    public const string BoxUnknown = "Kerf.Engine.Foundation.BoxUnknownException";

    private static readonly string[] Kinds = [Unconfirmed, Undecided, Unwatched, PastEnd, BoxUnknown];

    private static readonly Dictionary<string, string[]> Bases = new(StringComparer.Ordinal)
    {
        [Unconfirmed] = ["System.ArithmeticException", "System.SystemException", "System.Exception"],
        [Undecided] = ["System.ArithmeticException", "System.SystemException", "System.Exception"],
        [Unwatched] = ["System.ArithmeticException", "System.SystemException", "System.Exception"],
        [PastEnd] = ["System.InvalidOperationException", "System.SystemException", "System.Exception"],
        [BoxUnknown] = ["System.InvalidOperationException", "System.SystemException", "System.Exception"],
    };

    private readonly List<Method> _methods = [];
    private readonly Dictionary<(int, MethodDefinitionHandle), int> _ids = [];
    private readonly Dictionary<string, List<int>> _byType = new(StringComparer.Ordinal);
    private readonly Dictionary<string, bool> _visible = new(StringComparer.Ordinal);
    private readonly List<(int Kind, int Offset)>[] _throws;
    private readonly List<(int Callee, int Offset)>[] _calls;
    private readonly List<int>[] _callers;
    private readonly Region[][] _regions;
    private readonly List<int>[] _invokes;
    private readonly HashSet<(int, int)> _delegateSites = [];
    private readonly HashSet<int>[] _direct;
    private readonly int[] _escapes;

    private sealed record Method(int Assembly, MethodDefinitionHandle Handle, string Type, string Name, int ParameterCount,
                                 MethodAttributes Attributes, string Display, string ReturnType);

    private sealed record Region(int Start, int End, HashSet<string> Catches, bool All, bool Rethrows);

    private readonly record struct Instruction(int Offset, int Op, int Token);

    private readonly (PEReader Pe, MetadataReader Md)[] _assemblies;

    public ExpectedFailureEscapes(IEnumerable<Assembly> assemblies)
    {
        _assemblies = [.. assemblies.Select(a =>
        {
            var pe = new PEReader(File.OpenRead(a.Location));
            return (pe, pe.GetMetadataReader());
        })];
        for (int a = 0; a < _assemblies.Length; a++)
        {
            MetadataReader md = _assemblies[a].Md;
            foreach (TypeDefinitionHandle th in md.TypeDefinitions)
            {
                string type = TypeName(md, th);
                _visible[type] = IsVisible(md, th);
                List<int> list = _byType[type] = [];
                foreach (MethodDefinitionHandle mh in md.GetTypeDefinition(th).GetMethods())
                {
                    MethodDefinition def = md.GetMethodDefinition(mh);
                    MethodSignature<string> sig = def.DecodeSignature(new Signatures(), null);
                    _ids[(a, mh)] = _methods.Count;
                    list.Add(_methods.Count);
                    _methods.Add(new Method(a, mh, type, md.GetString(def.Name), sig.ParameterTypes.Length, def.Attributes,
                        $"{type}::{md.GetString(def.Name)}({string.Join(", ", sig.ParameterTypes)})", sig.ReturnType));
                }
            }
        }

        int n = _methods.Count;
        _throws = new List<(int, int)>[n];
        _calls = new List<(int, int)>[n];
        _callers = new List<int>[n];
        _regions = new Region[n][];
        _invokes = new List<int>[n];
        _direct = new HashSet<int>[n];
        _escapes = new int[n];
        for (int id = 0; id < n; id++)
        {
            Read(id);
        }

        for (int id = 0; id < n; id++)
        {
            _direct[id] = [.. _calls[id].Where(c => !_delegateSites.Contains((id, c.Offset))).Select(c => c.Callee)];
            foreach ((int callee, _) in _calls[id])
            {
                _callers[callee].Add(id);
            }
        }

        Propagate();
    }

    /// <summary>The public and protected methods of the public types outside <c>Kerf.Engine</c>, each with the kinds that
    /// can escape it (the exceptions' full names).</summary>
    public IEnumerable<(string Member, string ReturnType, string[] Escaping)> PublicMembers()
    {
        for (int id = 0; id < _methods.Count; id++)
        {
            Method m = _methods[id];
            MethodAttributes access = m.Attributes & MethodAttributes.MemberAccessMask;
            if (_visible.GetValueOrDefault(m.Type) && !m.Type.StartsWith("Kerf.Engine", StringComparison.Ordinal)
                && access is MethodAttributes.Public or MethodAttributes.Family or MethodAttributes.FamORAssem)
            {
                yield return (m.Display, m.ReturnType, Escaping(id));
            }
        }
    }

    /// <summary>The kinds that can escape every method whose display (<c>Type::Name(parameters)</c>) starts with
    /// <paramref name="display"/>.</summary>
    public string[] EscapingFrom(string display) =>
        [.. Enumerable.Range(0, _methods.Count).Where(i => _methods[i].Display.StartsWith(display, StringComparison.Ordinal))
            .SelectMany(Escaping).Distinct().Order(StringComparer.Ordinal)];

    /// <summary>The methods that call one whose display starts with <paramref name="display"/>.</summary>
    public string[] CallersOf(string display) =>
        [.. Enumerable.Range(0, _methods.Count).Where(i => _methods[i].Display.StartsWith(display, StringComparison.Ordinal))
            .SelectMany(i => _callers[i]).Distinct().Select(i => _methods[i].Display).Order(StringComparer.Ordinal)];

    /// <summary>A chain of calls from the method whose display starts with <paramref name="display"/> to a throw of
    /// <paramref name="kind"/> that escapes it, for a failure's message.</summary>
    public string Why(string display, string kind)
    {
        int k = Array.IndexOf(Kinds, kind);
        int start = Enumerable.Range(0, _methods.Count).First(i => _methods[i].Display.StartsWith(display, StringComparison.Ordinal) && (_escapes[i] & (1 << k)) != 0);
        var previous = new Dictionary<int, int> { [start] = -1 };
        var queue = new Queue<int>([start]);
        int end = start;
        while (queue.Count > 0)
        {
            int x = queue.Dequeue();
            if (_throws[x].Any(t => t.Kind == k && !CaughtAt(x, t.Offset, k)))
            {
                end = x;
                break;
            }
            foreach ((int c, int off) in _calls[x])
            {
                if (!previous.ContainsKey(c) && (_escapes[c] & (1 << k)) != 0 && !CaughtAt(x, off, k))
                {
                    previous[c] = x;
                    queue.Enqueue(c);
                }
            }
        }
        var chain = new List<string>();
        for (int x = end; x >= 0; x = previous[x])
        {
            chain.Add(_methods[x].Display);
        }
        chain.Reverse();
        return string.Join(Environment.NewLine + "  -> ", chain);
    }

    private string[] Escaping(int id) => [.. Kinds.Where((_, k) => (_escapes[id] & (1 << k)) != 0)];

    // ---- reading each method ----

    private void Read(int id)
    {
        _throws[id] = [];
        _calls[id] = [];
        _callers[id] = [];
        _invokes[id] = [];
        _regions[id] = [];
        Method m = _methods[id];
        (PEReader pe, MetadataReader md) = _assemblies[m.Assembly];
        MethodDefinition def = md.GetMethodDefinition(m.Handle);
        if (def.RelativeVirtualAddress == 0)
        {
            return;
        }
        MethodBodyBlock body = pe.GetMethodBody(def.RelativeVirtualAddress);
        List<Instruction> code = Decode(body.GetILBytes()!);

        var regions = new List<Region>();
        foreach (ExceptionRegion r in body.ExceptionRegions)
        {
            if (r.Kind is ExceptionRegionKind.Finally or ExceptionRegionKind.Fault)
            {
                continue;
            }
            bool rethrows = code.Any(x => x.Offset >= r.HandlerOffset && x.Offset < r.HandlerOffset + r.HandlerLength && x.Op == 0xFE1A);
            var catches = new HashSet<string>(StringComparer.Ordinal);
            bool all = false;
            if (r.Kind == ExceptionRegionKind.Catch)
            {
                string type = TypeName(md, r.CatchType);
                all = type is "System.Exception" or "System.Object";
                catches.Add(type);
            }
            else
            {
                Filter(m.Assembly, md, [.. code.Where(x => x.Offset >= r.FilterOffset && x.Offset < r.HandlerOffset)], catches, depth: 0);
            }
            regions.Add(new Region(r.TryOffset, r.TryOffset + r.TryLength, catches, all, rethrows));
        }

        // The locals' types, for a throw of a local (throw e; where e was made or caught before)
        string[] locals = body.LocalSignature.IsNil ? []
            : [.. md.GetStandaloneSignature(body.LocalSignature).DecodeLocalSignature(new Signatures(), null)];

        // Where a scope opened with InexactFits.Watch is open: from the call to the scope's Dispose after it (the using's
        // finally), or to the end. A fit reported there is the scope's, never thrown; before it opens or after it ends, it
        // throws as anywhere. Watched(lambda) needs no region: its own catch and scope are where the lambda runs
        var watched = new List<(int Start, int End)>();
        for (int i = 0; i < code.Count; i++)
        {
            Instruction x = code[i];
            if (x.Op is 0x28 or 0x6F or 0x73 or 0xFE06 or 0xFE07)
            {
                List<int> targets = Resolve(m.Assembly, md, MetadataTokens.EntityHandle(x.Token), out string type, out string name);
                if (type == "Kerf.InexactFits" && name is ("Watch" or "WatchIsolated"))
                {
                    // the scope's Dispose: called on Scope, or through IDisposable constrained to it (a using of a struct)
                    int end = 0;
                    for (int j = i + 1; j < code.Count && end == 0; j++)
                    {
                        if (code[j].Op is 0x28 or 0x6F)
                        {
                            Resolve(m.Assembly, md, MetadataTokens.EntityHandle(code[j].Token), out string dt, out string dn);
                            bool constrained = j > 0 && code[j - 1].Op == 0xFE16
                                && TypeName(md, MetadataTokens.EntityHandle(code[j - 1].Token)) == "Kerf.InexactFits/Scope";
                            if (dn == "Dispose" && (dt == "Kerf.InexactFits/Scope" || constrained))
                            {
                                end = code[j].Offset;
                            }
                        }
                    }
                    watched.Add((x.Offset, end > x.Offset ? end : int.MaxValue));
                }
                if (name == "Invoke" && targets.Count == 0)
                {
                    _invokes[id].Add(x.Offset);
                }
                if (x.Op is 0xFE06 or 0xFE07)
                {
                    _delegateSites.Add((id, x.Offset));
                }
                foreach (int t in targets)
                {
                    _calls[id].Add((t, x.Offset));
                }
                if (x.Op == 0x73 && type.Contains('<', StringComparison.Ordinal) && _byType.TryGetValue(type, out List<int>? closure))
                {
                    // a closure's construction: its lambdas are made here
                    _delegateSites.Add((id, x.Offset));
                    foreach (int t in closure)
                    {
                        _calls[id].Add((t, x.Offset));
                    }
                }
            }
            else if (x.Op is 0x7D or 0x7C or 0x7B && MetadataTokens.EntityHandle(x.Token) is { Kind: HandleKind.FieldDefinition } field)
            {
                // a struct state machine (an async method's or an iterator's), set up by its stub
                string owner = TypeName(md, md.GetFieldDefinition((FieldDefinitionHandle)field).GetDeclaringType());
                if (owner != m.Type && owner.Contains(">d__", StringComparison.Ordinal) && _byType.TryGetValue(owner, out List<int>? machine))
                {
                    foreach (int t in machine)
                    {
                        _calls[id].Add((t, x.Offset));
                    }
                }
            }
            else if (x.Op == 0x7A && i > 0 && Local(code[i - 1]) is int local && local < locals.Length)
            {
                // throw of a local: of its declared type (the engine's throw undecided; after a loop, AlgoTools)
                int k = Array.IndexOf(Kinds, locals[local].TrimEnd('?'));
                if (k >= 0)
                {
                    _throws[id].Add((k, x.Offset));
                }
            }
            else if (x.Op == 0x7A && i > 0 && code[i - 1].Op is 0x73 or 0x28 or 0x6F)
            {
                EntityHandle h = MetadataTokens.EntityHandle(code[i - 1].Token);
                Resolve(m.Assembly, md, h, out string type, out _);
                string thrown = code[i - 1].Op == 0x73 ? type : ReturnTypeOf(m.Assembly, md, h);
                int k = Array.IndexOf(Kinds, thrown);
                if (k >= 0)
                {
                    _throws[id].Add((k, x.Offset));
                }
            }
        }

        foreach ((int start, int end) in watched)
        {
            regions.Add(new Region(start, end, [Unwatched], false, false));
        }
        _regions[id] = [.. regions];
    }

    private void Filter(int assembly, MetadataReader md, List<Instruction> code, HashSet<string> catches, int depth)
    {
        foreach (Instruction x in code)
        {
            if (x.Op == 0x75)
            {
                catches.Add(TypeName(md, MetadataTokens.EntityHandle(x.Token)));
            }
            else if (x.Op is 0x28 or 0x6F)
            {
                List<int> targets = Resolve(assembly, md, MetadataTokens.EntityHandle(x.Token), out _, out string name);
                if (name == "IsKernelFailure")
                {
                    catches.UnionWith([Unconfirmed, Undecided, Unwatched, PastEnd]);
                }
                else if (depth == 0)
                {
                    foreach (int t in targets.Where(t => _methods[t].ReturnType == "bool"))
                    {
                        (PEReader pe, MetadataReader tmd) = _assemblies[_methods[t].Assembly];
                        MethodDefinition def = tmd.GetMethodDefinition(_methods[t].Handle);
                        if (def.RelativeVirtualAddress != 0)
                        {
                            Filter(_methods[t].Assembly, tmd, Decode(pe.GetMethodBody(def.RelativeVirtualAddress).GetILBytes()!), catches, 1);
                        }
                    }
                }
            }
        }
    }

    // ---- what is caught where ----

    private static bool Catches(Region r, int kind) =>
        !r.Rethrows && (r.All || r.Catches.Contains(Kinds[kind]) || Bases[Kinds[kind]].Any(r.Catches.Contains));

    private bool RegionCatches(int method, int offset, int kind) =>
        _regions[method].Any(r => offset >= r.Start && offset < r.End && Catches(r, kind));

    private bool TakesDelegate(int method) =>
        _methods[method].Display.Contains("Func<", StringComparison.Ordinal) || _methods[method].Display.Contains("Action", StringComparison.Ordinal);

    private bool CaughtAt(int method, int offset, int kind, int depth = 0)
    {
        if (RegionCatches(method, offset, kind))
        {
            return true;
        }
        if (!_delegateSites.Contains((method, offset)) || depth > 5)
        {
            return false;
        }
        // A delegate made here runs where the methods it is handed to run it
        return _direct[method].Any(h => TakesDelegate(h) && DelegateRunCaught(h, kind, depth));
    }

    private bool DelegateRunCaught(int method, int kind, int depth)
    {
        if (depth > 5)
        {
            return false;
        }
        if (_invokes[method].Any(s => RegionCatches(method, s, kind)))
        {
            return true;
        }
        foreach ((int callee, int offset) in _calls[method])
        {
            if (_delegateSites.Contains((method, offset)))
            {
                // A lambda of this method's that runs what it was given runs where that lambda is run
                if (_invokes[callee].Count > 0 && (_invokes[callee].Any(s => RegionCatches(callee, s, kind)) || CaughtAt(method, offset, kind, depth + 1)))
                {
                    return true;
                }
                continue;
            }
            if (TakesDelegate(callee) && ((RegionCatches(method, offset, kind) && _invokes[callee].Count > 0) || DelegateRunCaught(callee, kind, depth + 1)))
            {
                return true;
            }
        }
        return false;
    }

    private void Propagate()
    {
        var queue = new Queue<int>();
        var queued = new bool[_methods.Count];
        for (int id = 0; id < _methods.Count; id++)
        {
            foreach ((int kind, int offset) in _throws[id])
            {
                if (!CaughtAt(id, offset, kind))
                {
                    _escapes[id] |= 1 << kind;
                }
            }
            if (_escapes[id] != 0)
            {
                queue.Enqueue(id);
                queued[id] = true;
            }
        }
        while (queue.Count > 0)
        {
            int callee = queue.Dequeue();
            queued[callee] = false;
            foreach (int caller in _callers[callee].Distinct())
            {
                int before = _escapes[caller];
                foreach ((int c, int offset) in _calls[caller])
                {
                    if (c != callee)
                    {
                        continue;
                    }
                    for (int k = 0; k < Kinds.Length; k++)
                    {
                        if ((_escapes[callee] & (1 << k)) != 0 && (_escapes[caller] & (1 << k)) == 0 && !CaughtAt(caller, offset, k))
                        {
                            _escapes[caller] |= 1 << k;
                        }
                    }
                }
                if (_escapes[caller] != before && !queued[caller])
                {
                    queue.Enqueue(caller);
                    queued[caller] = true;
                }
            }
        }
    }

    // ---- metadata ----

    private List<int> Resolve(int assembly, MetadataReader md, EntityHandle h, out string type, out string name)
    {
        var found = new List<int>();
        type = name = "";
        switch (h.Kind)
        {
            case HandleKind.MethodDefinition:
                MethodDefinition def = md.GetMethodDefinition((MethodDefinitionHandle)h);
                type = TypeName(md, def.GetDeclaringType());
                name = md.GetString(def.Name);
                if (_ids.TryGetValue((assembly, (MethodDefinitionHandle)h), out int id))
                {
                    found.Add(id);
                }
                break;
            case HandleKind.MemberReference:
                MemberReference r = md.GetMemberReference((MemberReferenceHandle)h);
                if (r.GetKind() != MemberReferenceKind.Method)
                {
                    break;
                }
                type = TypeName(md, r.Parent);
                name = md.GetString(r.Name);
                int count = r.DecodeMethodSignature(new Signatures(), null).ParameterTypes.Length;
                if (_byType.TryGetValue(type, out List<int>? candidates))
                {
                    string n = name;
                    found.AddRange(candidates.Where(c => _methods[c].Name == n && _methods[c].ParameterCount == count));
                }
                break;
            case HandleKind.MethodSpecification:
                return Resolve(assembly, md, md.GetMethodSpecification((MethodSpecificationHandle)h).Method, out type, out name);
        }
        return found;
    }

    private string ReturnTypeOf(int assembly, MetadataReader md, EntityHandle h) => h.Kind switch
    {
        HandleKind.MethodDefinition => _methods[_ids[(assembly, (MethodDefinitionHandle)h)]].ReturnType,
        HandleKind.MemberReference => md.GetMemberReference((MemberReferenceHandle)h).DecodeMethodSignature(new Signatures(), null).ReturnType,
        HandleKind.MethodSpecification => ReturnTypeOf(assembly, md, md.GetMethodSpecification((MethodSpecificationHandle)h).Method),
        _ => "",
    };

    private static string TypeName(MetadataReader md, EntityHandle h)
    {
        switch (h.Kind)
        {
            case HandleKind.TypeDefinition:
                return TypeName(md, (TypeDefinitionHandle)h);
            case HandleKind.TypeReference:
                TypeReference r = md.GetTypeReference((TypeReferenceHandle)h);
                string name = md.GetString(r.Name);
                if (r.ResolutionScope.Kind == HandleKind.TypeReference)
                {
                    return TypeName(md, (TypeReferenceHandle)r.ResolutionScope) + "/" + name;
                }
                string ns = md.GetString(r.Namespace);
                return ns.Length == 0 ? name : ns + "." + name;
            case HandleKind.TypeSpecification:
                BlobReader blob = md.GetBlobReader(md.GetTypeSpecification((TypeSpecificationHandle)h).Signature);
                if (blob.ReadSignatureTypeCode() == SignatureTypeCode.GenericTypeInstance)
                {
                    blob.ReadSignatureTypeCode();
                    return TypeName(md, blob.ReadTypeHandle());
                }
                return "";
            default:
                return "";
        }
    }

    private static string TypeName(MetadataReader md, TypeDefinitionHandle h)
    {
        TypeDefinition t = md.GetTypeDefinition(h);
        string name = md.GetString(t.Name);
        TypeDefinitionHandle outer = t.GetDeclaringType();
        if (!outer.IsNil)
        {
            return TypeName(md, outer) + "/" + name;
        }
        string ns = md.GetString(t.Namespace);
        return ns.Length == 0 ? name : ns + "." + name;
    }

    private static bool IsVisible(MetadataReader md, TypeDefinitionHandle h)
    {
        TypeDefinition t = md.GetTypeDefinition(h);
        TypeAttributes visibility = t.Attributes & TypeAttributes.VisibilityMask;
        return t.GetDeclaringType().IsNil
            ? visibility == TypeAttributes.Public
            : visibility is TypeAttributes.NestedPublic or TypeAttributes.NestedFamily or TypeAttributes.NestedFamORAssem && IsVisible(md, t.GetDeclaringType());
    }

    // Type names as the displays and the return types need them: full names, generic instances by their definition's name
    // with their arguments
    private sealed class Signatures : ISignatureTypeProvider<string, object?>
    {
        public string GetArrayType(string element, ArrayShape shape) => element + "[]";
        public string GetByReferenceType(string element) => "ref " + element;
        public string GetFunctionPointerType(MethodSignature<string> signature) => "fnptr";
        public string GetGenericInstantiation(string generic, ImmutableArray<string> arguments) =>
            (generic.Contains('`', StringComparison.Ordinal) ? generic[..generic.IndexOf('`', StringComparison.Ordinal)] : generic) + "<" + string.Join(", ", arguments) + ">";
        public string GetGenericMethodParameter(object? context, int index) => "!!" + index;
        public string GetGenericTypeParameter(object? context, int index) => "!" + index;
        public string GetModifiedType(string modifier, string unmodified, bool isRequired) => unmodified;
        public string GetPinnedType(string element) => element;
        public string GetPointerType(string element) => element + "*";
        public string GetPrimitiveType(PrimitiveTypeCode code) => code switch
        {
            PrimitiveTypeCode.Boolean => "bool",
            PrimitiveTypeCode.Int32 => "int",
            PrimitiveTypeCode.Double => "double",
            PrimitiveTypeCode.Void => "void",
            PrimitiveTypeCode.String => "string",
            PrimitiveTypeCode.Object => "object",
            _ => code.ToString(),
        };
        public string GetSZArrayType(string element) => element + "[]";
        public string GetTypeFromDefinition(MetadataReader reader, TypeDefinitionHandle handle, byte rawTypeKind) => TypeName(reader, handle);
        public string GetTypeFromReference(MetadataReader reader, TypeReferenceHandle handle, byte rawTypeKind) => TypeName(reader, handle);
        public string GetTypeFromSpecification(MetadataReader reader, object? context, TypeSpecificationHandle handle, byte rawTypeKind) =>
            reader.GetTypeSpecification(handle).DecodeSignature(this, context);
    }

    // ---- IL ----

    private static readonly Dictionary<int, int> OperandSizes = BuildOperandSizes();

    private static Dictionary<int, int> BuildOperandSizes()
    {
        var sizes = new Dictionary<int, int>();
        foreach (FieldInfo f in typeof(System.Reflection.Emit.OpCodes).GetFields(BindingFlags.Public | BindingFlags.Static))
        {
            var op = (System.Reflection.Emit.OpCode)f.GetValue(null)!;
            sizes[(ushort)op.Value] = op.OperandType switch
            {
                System.Reflection.Emit.OperandType.InlineNone => 0,
                System.Reflection.Emit.OperandType.ShortInlineI or System.Reflection.Emit.OperandType.ShortInlineVar
                    or System.Reflection.Emit.OperandType.ShortInlineBrTarget => 1,
                System.Reflection.Emit.OperandType.InlineVar => 2,
                System.Reflection.Emit.OperandType.InlineI8 or System.Reflection.Emit.OperandType.InlineR => 8,
                System.Reflection.Emit.OperandType.InlineSwitch => -1,
                _ => 4,
            };
        }
        return sizes;
    }

    // The local an instruction loads: ldloc.0 to .3, ldloc.s, ldloc; null for any other
    private static int? Local(Instruction x) => x.Op switch
    {
        >= 0x06 and <= 0x09 => x.Op - 0x06,
        0x11 or 0xFE0C => x.Token,
        _ => null,
    };

    private static List<Instruction> Decode(byte[] il)
    {
        var code = new List<Instruction>();
        int i = 0;
        while (i < il.Length)
        {
            int start = i;
            int op = il[i++];
            if (op == 0xFE)
            {
                op = 0xFE00 | il[i++];
            }
            int size = OperandSizes.GetValueOrDefault(op);
            int token = 0;
            if (size == -1)
            {
                int n = BitConverter.ToInt32(il, i);
                i += 4 + (4 * n);
            }
            else
            {
                token = size switch
                {
                    4 => BitConverter.ToInt32(il, i),
                    2 => BitConverter.ToUInt16(il, i),
                    1 => il[i],
                    _ => 0,
                };
                i += size;
            }
            code.Add(new Instruction(start, op, token));
        }
        return code;
    }
}
