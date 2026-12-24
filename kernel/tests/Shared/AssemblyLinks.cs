// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Reflection;
using System.Reflection.Emit;
using System.Reflection.Metadata;
using System.Reflection.Metadata.Ecma335;
using System.Reflection.PortableExecutable;

namespace Kerf.Tests.Shared;

/// <summary>
/// The links between the types of one compiled assembly, and the source files each type is written in, read from the
/// .dll and its .pdb (decision 72001). A link is any use of one type by another: in a method's body (calls, fields,
/// casts, <c>typeof</c>, locals, <c>catch</c>), a signature, a field's type, a base type or interface, a constraint, an
/// attribute or its arguments, and any generic argument in these.
/// </summary>
/// <remarks>
/// <para>Types are counted by their outermost type, so a lambda, an iterator or any other nested class belongs to the type it
/// is written in. A type and its generic namesakes (<c>Foo</c>, <c>Foo&lt;T&gt;</c>) are one.</para>
/// <para>Constants and <c>nameof</c> leave nothing in compiled code, so a use of only these is not seen.</para>
/// </remarks>
internal sealed class AssemblyLinks
{
    /// <summary>One use: <paramref name="Where"/> says how <paramref name="From"/> uses <paramref name="To"/>.</summary>
    public readonly record struct Link(string From, string To, string Where);

    private static readonly Dictionary<int, OperandType> Operands = typeof(OpCodes).GetFields()
        .Select(f => f.GetValue(null)).OfType<OpCode>().ToDictionary(o => (int)(ushort)o.Value, o => o.OperandType);

    private readonly HashSet<Link> _links = [];
    private readonly SortedDictionary<string, SortedSet<string>> _files = new(StringComparer.Ordinal);
    private readonly PEReader _image;
    private readonly MetadataReader _reader;
    private readonly Names _names;

    private AssemblyLinks(PEReader image, MetadataReader symbols)
    {
        _image = image;
        _reader = image.GetMetadataReader();
        _names = new Names(_reader);
        foreach (TypeDefinitionHandle handle in _reader.TypeDefinitions)
        {
            ReadType(handle);
        }

        ReadFiles(symbols);
    }

    /// <summary>Every link between two different types of the assembly.</summary>
    public IReadOnlyCollection<Link> Links => _links;

    /// <summary>
    /// Each type written in a source file (full name, without arity), with its files' paths, forward slashes. Types the
    /// compiler makes for itself have none and are left out.
    /// </summary>
    public IReadOnlyDictionary<string, SortedSet<string>> Files => _files;

    /// <summary>Reads the assembly at <paramref name="path"/>, whose .pdb is beside it or inside it.</summary>
    public static AssemblyLinks Read(string path)
    {
        using var image = new PEReader(File.OpenRead(path));
        if (!image.TryOpenAssociatedPortablePdb(path, p => File.Exists(p) ? File.OpenRead(p) : null, out MetadataReaderProvider? provider, out _)
            || provider is null)
        {
            throw new InvalidOperationException($"No .pdb of this build was found for {path}. The area test reads which file each type is in from it: rebuild with symbols (the default).");
        }

        using (provider)
        {
            return new AssemblyLinks(image, provider.GetMetadataReader());
        }
    }

    private void ReadFiles(MetadataReader symbols)
    {
        // A type with no code (an enum, an interface) has its files listed here instead (portable PDB, TypeDefinitionDocuments)
        var typeDocuments = new Guid("932E74BC-DBA9-4478-8D46-0F32A7BAB3D3");
        foreach (TypeDefinitionHandle handle in _reader.TypeDefinitions)
        {
            var documents = new HashSet<DocumentHandle>();
            foreach (MethodDefinitionHandle method in _reader.GetTypeDefinition(handle).GetMethods())
            {
                MethodDebugInformation debug = symbols.GetMethodDebugInformation(method);
                if (!debug.Document.IsNil)
                {
                    documents.Add(debug.Document);
                }
                else if (!debug.SequencePointsBlob.IsNil)
                {
                    // A constructor whose field initialisers are in several files
                    documents.UnionWith(debug.GetSequencePoints().Select(p => p.Document));
                }
            }

            foreach (CustomDebugInformationHandle info in symbols.GetCustomDebugInformation(handle))
            {
                CustomDebugInformation value = symbols.GetCustomDebugInformation(info);
                if (symbols.GetGuid(value.Kind) == typeDocuments)
                {
                    BlobReader blob = symbols.GetBlobReader(value.Value);
                    while (blob.RemainingBytes > 0)
                    {
                        documents.Add(MetadataTokens.DocumentHandle(blob.ReadCompressedInteger()));
                    }
                }
            }

            foreach (DocumentHandle document in documents)
            {
                string file = symbols.GetString(symbols.GetDocument(document).Name).Replace('\\', '/');
                string type = _names.Of(handle);
                if (!_files.TryGetValue(type, out SortedSet<string>? files))
                {
                    _files.Add(type, files = new SortedSet<string>(StringComparer.Ordinal));
                }

                files.Add(file);
            }
        }
    }

    private void ReadType(TypeDefinitionHandle handle)
    {
        TypeDefinition type = _reader.GetTypeDefinition(handle);
        var user = new User(this, _names.Of(handle));

        user.Token(type.BaseType, "as its base type");
        foreach (InterfaceImplementationHandle i in type.GetInterfaceImplementations())
        {
            user.Token(_reader.GetInterfaceImplementation(i).Interface, "as an interface it implements");
        }

        user.Attributes(type.GetCustomAttributes(), "in an attribute on the type");
        user.Constraints(type.GetGenericParameters(), "in a constraint of the type");

        foreach (FieldDefinitionHandle f in type.GetFields())
        {
            FieldDefinition field = _reader.GetFieldDefinition(f);
            string name = _reader.GetString(field.Name);
            field.DecodeSignature(user.In($"as the type of field {name}"), null);
            user.Attributes(field.GetCustomAttributes(), $"in an attribute on field {name}");
        }

        foreach (PropertyDefinitionHandle p in type.GetProperties())
        {
            PropertyDefinition property = _reader.GetPropertyDefinition(p);
            user.Attributes(property.GetCustomAttributes(), $"in an attribute on property {_reader.GetString(property.Name)}");
        }

        foreach (EventDefinitionHandle e in type.GetEvents())
        {
            EventDefinition @event = _reader.GetEventDefinition(e);
            user.Attributes(@event.GetCustomAttributes(), $"in an attribute on event {_reader.GetString(@event.Name)}");
        }

        foreach (MethodDefinitionHandle m in type.GetMethods())
        {
            MethodDefinition method = _reader.GetMethodDefinition(m);
            string name = _reader.GetString(method.Name);
            method.DecodeSignature(user.In($"in the signature of {name}"), null);
            user.Attributes(method.GetCustomAttributes(), $"in an attribute on {name}");
            user.Constraints(method.GetGenericParameters(), $"in a constraint of {name}");
            foreach (ParameterHandle p in method.GetParameters())
            {
                user.Attributes(_reader.GetParameter(p).GetCustomAttributes(), $"in an attribute on a parameter of {name}");
            }

            if (method.RelativeVirtualAddress != 0)
            {
                ReadBody(_image.GetMethodBody(method.RelativeVirtualAddress), user, $"in the body of {name}");
            }
        }
    }

    private void ReadBody(MethodBodyBlock body, User user, string where)
    {
        if (!body.LocalSignature.IsNil)
        {
            _reader.GetStandaloneSignature(body.LocalSignature).DecodeLocalSignature(user.In(where), null);
        }

        foreach (ExceptionRegion region in body.ExceptionRegions)
        {
            user.Token(region.CatchType, where);
        }

        BlobReader il = body.GetILReader();
        while (il.RemainingBytes > 0)
        {
            int code = il.ReadByte();
            code = code == 0xFE ? 0xFE00 | il.ReadByte() : code;
            switch (Operands[code])
            {
                case OperandType.InlineNone:
                    break;
                case OperandType.ShortInlineBrTarget or OperandType.ShortInlineI or OperandType.ShortInlineVar:
                    il.ReadByte();
                    break;
                case OperandType.InlineVar:
                    il.ReadInt16();
                    break;
                case OperandType.InlineI8 or OperandType.InlineR:
                    il.ReadInt64();
                    break;
                case OperandType.InlineSwitch:
                    int targets = il.ReadInt32();
                    il.Offset += 4 * targets;
                    break;
                case OperandType.InlineField or OperandType.InlineMethod or OperandType.InlineTok or OperandType.InlineType or OperandType.InlineSig:
                    user.Token(MetadataTokens.EntityHandle(il.ReadInt32()), where);
                    break;
                case OperandType.InlineBrTarget or OperandType.InlineI or OperandType.InlineString or OperandType.ShortInlineR:
                    il.ReadInt32();
                    break;
                default:
                    throw new BadImageFormatException($"{user.Name}: instruction {code:x} isn't known to this reader");
            }
        }
    }

    /// <summary>The names of the assembly's own types: the outermost type's, without arity.</summary>
    private sealed class Names(MetadataReader reader)
    {
        private readonly Dictionary<TypeDefinitionHandle, string> _of = [];
        private HashSet<string>? _all;

        public string Of(TypeDefinitionHandle handle)
        {
            if (!_of.TryGetValue(handle, out string? name))
            {
                TypeDefinition type = reader.GetTypeDefinition(handle);
                name = type.GetDeclaringType().IsNil ? Full(reader.GetString(type.Namespace), reader.GetString(type.Name)) : Of(type.GetDeclaringType());
                _of.Add(handle, name);
            }

            return name;
        }

        /// <summary>The assembly's types in the name of a type given to an attribute: <c>A.B`1[[C.D, X]]+E, X</c>.</summary>
        public IEnumerable<string> In(string written)
        {
            _all ??= [.. reader.TypeDefinitions.Select(Of)];
            return written.Split('[', ']', ',', '+', '*', '&', ' ').Select(p => p.Split('`')[0]).Where(_all.Contains);
        }

        private static string Full(string space, string name)
        {
            // A type private to its file is compiled as <File>F0123…__Name
            int local = name.StartsWith('<') ? name.IndexOf("__", StringComparison.Ordinal) : -1;
            name = (local > 0 && name.Contains(">F", StringComparison.Ordinal) ? name[(local + 2)..] : name).Split('`')[0];
            return space.Length == 0 ? name : $"{space}.{name}";
        }
    }

    /// <summary>
    /// Records what one type uses. As a signature's provider it records every type the signature names, generic arguments
    /// included; the values it returns only serve attributes, whose arguments' types it has to know.
    /// </summary>
    private sealed class User(AssemblyLinks links, string name) : ISignatureTypeProvider<string, object?>, ICustomAttributeTypeProvider<string>
    {
        private const string SystemType = "System.Type";
        private readonly MetadataReader _reader = links._reader;
        private string _where = "";

        public string Name => name;

        public User In(string where)
        {
            _where = where;
            return this;
        }

        private void Uses(string type)
        {
            if (type != name)
            {
                links._links.Add(new Link(name, type, _where));
            }
        }

        public void Token(EntityHandle handle, string where)
        {
            _where = where;
            Token(handle);
        }

        private void Token(EntityHandle handle)
        {
            if (handle.IsNil)
            {
                return;
            }

            switch (handle.Kind)
            {
                case HandleKind.TypeDefinition:
                    Uses(links._names.Of((TypeDefinitionHandle)handle));
                    break;
                case HandleKind.TypeSpecification:
                    _reader.GetTypeSpecification((TypeSpecificationHandle)handle).DecodeSignature(this, null);
                    break;
                case HandleKind.MethodDefinition:
                    Token(_reader.GetMethodDefinition((MethodDefinitionHandle)handle).GetDeclaringType());
                    break;
                case HandleKind.FieldDefinition:
                    Token(_reader.GetFieldDefinition((FieldDefinitionHandle)handle).GetDeclaringType());
                    break;
                case HandleKind.MemberReference:
                    Token(_reader.GetMemberReference((MemberReferenceHandle)handle).Parent);
                    break;
                case HandleKind.MethodSpecification:
                    MethodSpecification method = _reader.GetMethodSpecification((MethodSpecificationHandle)handle);
                    Token(method.Method);
                    method.DecodeSignature(this, null);
                    break;
                case HandleKind.StandaloneSignature:
                    _reader.GetStandaloneSignature((StandaloneSignatureHandle)handle).DecodeMethodSignature(this, null);
                    break;
                case HandleKind.TypeReference or HandleKind.ModuleReference:
                    break;
                default:
                    throw new BadImageFormatException($"{name}: a {handle.Kind} token {_where} isn't known to this reader");
            }
        }

        public void Attributes(CustomAttributeHandleCollection attributes, string where)
        {
            _where = where;
            foreach (CustomAttributeHandle handle in attributes)
            {
                CustomAttribute attribute = _reader.GetCustomAttribute(handle);
                Token(attribute.Constructor);
                attribute.DecodeValue(this);
            }
        }

        public void Constraints(GenericParameterHandleCollection parameters, string where)
        {
            foreach (GenericParameterHandle p in parameters)
            {
                foreach (GenericParameterConstraintHandle c in _reader.GetGenericParameter(p).GetConstraints())
                {
                    Token(_reader.GetGenericParameterConstraint(c).Type, where);
                }
            }
        }

        public string GetTypeFromDefinition(MetadataReader reader, TypeDefinitionHandle handle, byte rawTypeKind)
        {
            string type = links._names.Of(handle);
            Uses(type);
            return type;
        }

        public string GetTypeFromReference(MetadataReader reader, TypeReferenceHandle handle, byte rawTypeKind)
        {
            TypeReference type = reader.GetTypeReference(handle);
            return $"{reader.GetString(type.Namespace)}.{reader.GetString(type.Name)}";
        }

        public string GetTypeFromSpecification(MetadataReader reader, object? genericContext, TypeSpecificationHandle handle, byte rawTypeKind) =>
            reader.GetTypeSpecification(handle).DecodeSignature(this, genericContext);

        // An attribute's typeof(…) argument, or the enum a named argument is of
        public string GetTypeFromSerializedName(string typeName)
        {
            foreach (string type in links._names.In(typeName))
            {
                Uses(type);
            }

            return typeName;
        }

        public string GetSystemType() => SystemType;

        public bool IsSystemType(string type) => type == SystemType;

        // An enum of an attribute's argument. None in Kerf's code is anything but an int; one that is misreads here and throws
        public PrimitiveTypeCode GetUnderlyingEnumType(string type) => PrimitiveTypeCode.Int32;

        public string GetSZArrayType(string elementType) => elementType;

        public string GetArrayType(string elementType, ArrayShape shape) => elementType;

        public string GetByReferenceType(string elementType) => elementType;

        public string GetPointerType(string elementType) => elementType;

        public string GetPinnedType(string elementType) => elementType;

        public string GetFunctionPointerType(MethodSignature<string> signature) => "";

        public string GetGenericInstantiation(string genericType, ImmutableArray<string> typeArguments) => genericType;

        public string GetGenericMethodParameter(object? genericContext, int index) => "";

        public string GetGenericTypeParameter(object? genericContext, int index) => "";

        public string GetModifiedType(string modifier, string unmodifiedType, bool isRequired) => unmodifiedType;

        public string GetPrimitiveType(PrimitiveTypeCode typeCode) => typeCode.ToString();
    }
}
