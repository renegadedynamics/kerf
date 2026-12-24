# Kerf.Kernel

A managed .NET CAD kernel derived from [Open CASCADE Technology](https://github.com/Open-Cascade-SAS/OCCT) (OCCT) 8.0.1,
ported to C# and redesigned for .NET. See [docs/api](docs/api/README.md) for the public API,
[docs/design.md](docs/design.md) for the design and [docs/port-status.md](docs/port-status.md) for what has been ported.

- **Pure managed code**: no native libraries, no P/Invoke.
- **.NET names:** the public API is in namespaces by area (`Kerf.Geometry`, `Kerf.Topology`, `Kerf.Booleans`…), without
  OCCT's package prefixes, and members follow .NET's naming. The algorithms are internal, in `Kerf.Engine.<Area>`.
  [docs/api/kerf.map](docs/api/kerf.map) says what each OCCT name became, so OCCT's documentation can still be found;
  each derived file names its OCCT source in a `// Port of:` header.
- **Immutable**: every value you get back is immutable.
- **Results**: an operation that can fail for an expected reason returns a `Result`, with diagnostics.

```csharp
using Kerf.Geometry;

Transform3D rotation = Transform3D.Rotation(Axis3D.ZAxis, Angle.RightAngle);   // angles are Angle: FromDegrees/FromRadians
Point3D point = new Point3D(1, 0, 0).Transformed(rotation);   // (0, 1, 0); the original is unchanged
```

## Assemblies

| Assembly | What |
|---|---|
| `Kerf.Kernel.Foundation` | Maths, geometric values (`Point3D`, `Transform3D`…), bounding boxes, the engine's foundations |
| `Kerf.Kernel.ModelingData` | Curves and surfaces, topology (`Shape`, `Edge`, `Face`…), adaptors, extrema |
| `Kerf.Kernel.ModelingAlgorithms` | Construction, Booleans, fillets, offsets, features, healing, meshing |
| `Kerf.Kernel.DataExchange` | STEP, STL, glTF, 3MF, OBJ and BREP |

## Runtime settings for a host

These belong to the application, not the library. For work on many threads, such as a spreadsheet recalculating workbooks at once:

```xml
<PropertyGroup>
  <ServerGarbageCollection>true</ServerGarbageCollection>
  <ConcurrentGarbageCollection>true</ConcurrentGarbageCollection>
  <TieredPGO>false</TieredPGO>
</PropertyGroup>
<ItemGroup>
  <RuntimeHostConfigurationOption Include="System.Runtime.TieredCompilation.CallCountingDelayMs" Value="0" />
</ItemGroup>
```

Measured on 24 logical processors, a round of 24 copies of Bento's examples takes 620 ms against 2,700 ms with the runtime's defaults, and a single recalculation 180 ms against 360, at a peak of about 400 MB against 200. Leave the server collector's dynamic adaptation (DATAS) on: turning it off gains little and takes about 700 MB. Without PGO, code that has settled for minutes is about 6% slower, so a long batch job may prefer to leave it on. See [docs/performance.md](docs/performance.md), "Unit 11D".

**On a machine the process shares with other busy processes, keep the workstation collector** (leave out the first two lines): there the server collector's pauses ran to 5 to 14 s a round of the same benchmark, once 118 s, as each heap's thread waits for the processor it is tied to, where the workstation collector's stayed under 1.5 s. The tiering settings help under either collector, cutting a parallel run's processor time by 35% to 45%. `GCNoAffinitize` may suit a shared machine with the server collector; `GCConserveMemory` doesn't help. See [docs/performance.md](docs/performance.md), "Parallelism (unit 14F)".

**Set `TieredCompilationQuickJitForLoops` to false, on arm64 at least, until .NET fixes its JIT** (decision 2844):

```xml
<PropertyGroup>
  <TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>
</PropertyGroup>
```

.NET 10.0.11's JIT on arm64 (found on Apple silicon) can miscompile a method swapped for optimised code part way through
a long loop (on-stack replacement): a struct ending in a `Vector3` is stored with a 16-byte store over the local beside
it, and a value read afterwards is quietly wrong. [tools/jit-osr-repro](tools/jit-osr-repro) reproduces it in 70 lines
with no Kerf at all. With the setting, methods with loops are compiled optimised from their first call and never
replaced mid-loop; it can only be set by the application (or as `System.Runtime.TieredCompilation.QuickJitForLoops` in
its `runtimeconfig.json`), not by a library, and it costs some start-up (opening Bento's examples 597 ms against 512,
unit 11C). Kerf's own tests, benchmarks and samples set it. WebAssembly, which has no tiered JIT, isn't affected.

Beyond `TieredPGO` and `CallCountingDelayMs` above, no tiering setting helps opening (unit 11C tried quick JIT, quick JIT for loops, on-stack replacement and the background worker's timeout). An application that ships its own runtime can go further by publishing self-contained with `PublishReadyToRunComposite`: opening 419 ms against 509 on Bento's examples, at 169 MB for the whole application, measured on assemblies built from source rather than from the packages. If it publishes ReadyToRun at all, setting `PublishReadyToRunCrossgen2ExtraArgs` to `--opt-cross-module:*;--Ot` compiles Kerf as 0.7.0's packages were compiled, and should help its own generics over Kerf's types too (not measured).

**What the packages carry, and faster startup.** From 0.8.0 each package carries IL only, in `lib/net10.0`: the same files on every platform, for any CPU, and every host gets them, however it builds (decision 2537). The JIT compiles Kerf's methods as they're first used, which ReadyToRun code would have saved: about a third of the opening of Bento's examples (unit 9E, [docs/performance.md](docs/performance.md)). **An application that wants faster startup sets `PublishReadyToRun` in its own publish,** for the platform it publishes for: `dotnet publish -r win-x64 -p:PublishReadyToRun=true`, or `<PublishReadyToRun>true</PublishReadyToRun>` with a `RuntimeIdentifier` in its project. That compiles Kerf ahead of time with the application, from the packages' IL, which `kernel/tools/pack-nuget.ps1` checks on every pack; the setting above compiles it as 0.7.0's packages were. `dotnet run` and a plain `dotnet build` don't publish, so they use the JIT. .NET uses ReadyToRun code only from an assembly loaded from a file into a context that isn't collectible. The layout has changed in each of the last three releases: 0.3.0 to 0.6.0 carried only a ReadyToRun build for Windows x64, in `lib`, which .NET refuses on any other platform; 0.7.0 carried the IL in `lib` and that build in `runtimes/win-x64/lib/net10.0` (decision 2466); 0.8.0 the IL alone. A host that copied `runtimes/win-x64` out of 0.7.0's packages itself takes `lib` now.

## Building

Requirements: the .NET 10 SDK and git.

```powershell
./tools/get-occt.ps1          # OCCT V8_0_1 source into .deps/occt-src (for the corpus test and port status)
./tools/get-occt-testdata.ps1 # OCCT's test data (99 MB) into .deps/occt-testdata, for the Draw corpus
dotnet test
```

`tests/Kerf.Kernel.Oracle.Tests` compares the port with native OCCT's results, recorded when native OCCT was still built
(unit 10A) and frozen since it went (unit 10B): see [docs/oracle-testing.md](docs/oracle-testing.md).

## Contributing

[docs/design-rules.md](docs/design-rules.md) gives the rules for new and redesigned code (phase 10);
[docs/areas.md](docs/areas.md) says which part of the code may use which, and the test that checks it;
[docs/translation-rules.md](docs/translation-rules.md) says how C++ became C# until phase 10, and
[docs/porting-playbook.md](docs/porting-playbook.md) the steps for porting a package.

## Licence

GNU Lesser General Public License 2.1 with the Open CASCADE exception, as OCCT: see [LICENSE](LICENSE),
[OCCT_LGPL_EXCEPTION.txt](OCCT_LGPL_EXCEPTION.txt) and [NOTICE](NOTICE). Kerf.Kernel is a modified version of OCCT 8.0.1
and isn't endorsed by Open Cascade SAS. Delabella's port (`BRepMesh/delabella.cs`) keeps its MIT licence: see
[THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
