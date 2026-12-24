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
/// attribute or its arguments, the signature of any member it calls or reads, and any generic argument in these.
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
    private readonly HashSet<CustomAttributeHandle> _attributes = [];
    private string _where = ""; // what is being read, for the links and for a failure

    private AssemblyLinks(PEReader image, MetadataReader symbols)
    {
        _image = image;
        _reader = image.GetMetadataReader();
        _names = new Names(_reader);
        foreach (TypeDefinitionHandle handle in _reader.TypeDefinitions)
        {
            try
            {
                ReadType(handle);
            }
            catch (Exception e)
            {
                throw new BadImageFormatException($"The type {_names.Written(handle)} can't be read, {_where}: {e.Message}", e);
            }
        }

        CheckAttributesRead();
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

    // An attribute on something this reader doesn't look at would be a link missed in silence. The assembly's own belong to no type
    private void CheckAttributesRead()
    {
        foreach (CustomAttributeHandle handle in _reader.CustomAttributes.Where(a => !_attributes.Contains(a)))
        {
            HandleKind owner = _reader.GetCustomAttribute(handle).Parent.Kind;
            if (owner is not (HandleKind.AssemblyDefinition or HandleKind.ModuleDefinition))
            {
                throw new BadImageFormatException($"An attribute on a {owner} isn't read by this reader");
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
            InterfaceImplementation implementation = _reader.GetInterfaceImplementation(i);
            user.Token(implementation.Interface, "as an interface it implements");
            user.Attributes(implementation.GetCustomAttributes(), "in an attribute on an interface it implements");
        }

        user.Attributes(type.GetCustomAttributes(), "in an attribute on the type");
        user.TypeParameters(type.GetGenericParameters(), "the type");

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
            user.TypeParameters(method.GetGenericParameters(), name);
            foreach (ParameterHandle p in method.GetParameters())
            {
                user.Attributes(_reader.GetParameter(p).GetCustomAttributes(), $"in an attribute on a parameter or the return value of {name}");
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

        /// <summary>The type's name as reflection writes it, with the assembly's: <c>A.B+C, X</c>.</summary>
        public string Written(TypeDefinitionHandle handle)
        {
            TypeDefinition type = reader.GetTypeDefinition(handle);
            string name = reader.GetString(type.Name);
            for (; !type.GetDeclaringType().IsNil; name = $"{reader.GetString(type.Name)}+{name}")
            {
                type = reader.GetTypeDefinition(type.GetDeclaringType());
            }

            return Written(type.Namespace, name, reader.GetString(reader.GetAssemblyDefinition().Name));
        }

        /// <summary>The same for a type of another assembly.</summary>
        public string Written(TypeReferenceHandle handle)
        {
            TypeReference type = reader.GetTypeReference(handle);
            string name = reader.GetString(type.Name);
            for (; type.ResolutionScope.Kind == HandleKind.TypeReference; name = $"{reader.GetString(type.Name)}+{name}")
            {
                type = reader.GetTypeReference((TypeReferenceHandle)type.ResolutionScope);
            }

            return Written(type.Namespace, name, type.ResolutionScope.Kind == HandleKind.AssemblyReference
                ? reader.GetString(reader.GetAssemblyReference((AssemblyReferenceHandle)type.ResolutionScope).Name)
                : reader.GetString(reader.GetAssemblyDefinition().Name));
        }

        private string Written(StringHandle space, string name, string assembly) =>
            space.IsNil ? $"{name}, {assembly}" : $"{reader.GetString(space)}.{name}, {assembly}";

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
        private readonly MetadataReader _reader = links._reader;

        public string Name => name;

        public User In(string where)
        {
            links._where = where;
            return this;
        }

        private void Uses(string type)
        {
            if (type != name)
            {
                links._links.Add(new Link(name, type, links._where));
            }
        }

        public void Token(EntityHandle handle, string where)
        {
            links._where = where;
            Token(handle);
        }

        // A member's own signature counts too: s.Assurance uses the type it returns, though nothing here names it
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
                    MethodDefinition called = _reader.GetMethodDefinition((MethodDefinitionHandle)handle);
                    Token(called.GetDeclaringType());
                    called.DecodeSignature(this, null);
                    break;
                case HandleKind.FieldDefinition:
                    FieldDefinition field = _reader.GetFieldDefinition((FieldDefinitionHandle)handle);
                    Token(field.GetDeclaringType());
                    field.DecodeSignature(this, null);
                    break;
                case HandleKind.MemberReference:
                    MemberReference member = _reader.GetMemberReference((MemberReferenceHandle)handle);
                    Token(member.Parent);
                    if (member.GetKind() == MemberReferenceKind.Field)
                    {
                        member.DecodeFieldSignature(this, null);
                    }
                    else
                    {
                        member.DecodeMethodSignature(this, null);
                    }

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
                    throw new BadImageFormatException($"{name}: a {handle.Kind} token isn't known to this reader");
            }
        }

        public void Attributes(CustomAttributeHandleCollection attributes, string where)
        {
            links._where = where;
            foreach (CustomAttributeHandle handle in attributes)
            {
                CustomAttribute attribute = _reader.GetCustomAttribute(handle);
                Token(attribute.Constructor);
                attribute.DecodeValue(this);
                links._attributes.Add(handle);
            }
        }

        public void TypeParameters(GenericParameterHandleCollection parameters, string of)
        {
            foreach (GenericParameterHandle p in parameters)
            {
                GenericParameter parameter = _reader.GetGenericParameter(p);
                Attributes(parameter.GetCustomAttributes(), $"in an attribute on a type parameter of {of}");
                foreach (GenericParameterConstraintHandle c in parameter.GetConstraints())
                {
                    GenericParameterConstraint constraint = _reader.GetGenericParameterConstraint(c);
                    Token(constraint.Type, $"in a constraint of {of}");
                    Attributes(constraint.GetCustomAttributes(), $"in an attribute on a constraint of {of}");
                }
            }
        }

        public string GetTypeFromDefinition(MetadataReader reader, TypeDefinitionHandle handle, byte rawTypeKind)
        {
            Uses(links._names.Of(handle));
            return links._names.Written(handle);
        }

        public string GetTypeFromReference(MetadataReader reader, TypeReferenceHandle handle, byte rawTypeKind) => links._names.Written(handle);

        public string GetTypeFromSpecification(MetadataReader reader, object? genericContext, TypeSpecificationHandle handle, byte rawTypeKind) =>
            reader.GetTypeSpecification(handle).DecodeSignature(this, genericContext);

        // An attribute's typeof(…) argument, or the enum a named argument is of
        public string GetTypeFromSerializedName(string? typeName)
        {
            // null where the attribute was given a null type
            if (typeName is null)
            {
                return "";
            }

            foreach (string type in links._names.In(typeName))
            {
                Uses(type);
            }

            return typeName;
        }

        public string GetSystemType() => "System.Type, System.Runtime";

        public bool IsSystemType(string type) => type.StartsWith("System.Type,", StringComparison.Ordinal);

        // How many bytes an enum given to an attribute takes. A name without an assembly is this one's, or the runtime's
        public PrimitiveTypeCode GetUnderlyingEnumType(string type)
        {
            Type? found = Type.GetType(type) ?? Type.GetType($"{type}, {_reader.GetString(_reader.GetAssemblyDefinition().Name)}");
            return found is { IsEnum: true }
                ? Enum.Parse<PrimitiveTypeCode>(Enum.GetUnderlyingType(found).Name)
                : throw new BadImageFormatException($"the enum '{type}' given to an attribute wasn't found");
        }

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
