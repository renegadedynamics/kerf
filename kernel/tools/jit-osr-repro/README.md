# On-stack replacement on arm64 overwrites a Vector3 local with a struct field's 16-byte store

A self-contained repro (no packages) of a .NET 10 JIT fault found in Swarf's print checks (Swarf's conventions, C4),
kept here because Kerf's test, benchmark and sample projects set the workaround and its changelog asks callers to
(decision 10101). The bug report below is ready to file at https://github.com/dotnet/runtime/issues; nothing has been
filed. Its own `Directory.Build.props` keeps Kerf's build settings out of it, and it is in no solution.

## Environment

- .NET SDK 10.0.400 (commit 14fbf8d527), Microsoft.NETCore.App 10.0.11 (host commit e2f47b0110), Homebrew's build
- macOS 26.6.2, RID osx-arm64, Apple M1 Pro (Apple silicon, arm64)
- Not tried on x64 or on Linux/Windows arm64.

## Run

```
dotnet build -c Release
dotnet bin/Release/net10.0/jit-repro.dll
```

Wrong (default settings), exit code 3:

```
pass 0: centres' X 1E-45 1E-45 1E-45: WRONG
pass 1: centres' X 1E-45 1E-45 1E-45: WRONG
pass 2: centres' X 1E-45 1E-45 1E-45: WRONG
```

(In variants of the program the garbage is 0, the 4 bytes after a return buffer.)

Right, exit code 0:

```
pass 0: centres' X 1 11 21: right
pass 1: centres' X 1 11 21: right
pass 2: centres' X 1 11 21: right
```

| Setting | Result |
|---|---|
| default | WRONG |
| `DOTNET_TC_OnStackReplacement=0` | right |
| `DOTNET_TieredCompilation=0` | right |
| `DOTNET_TC_QuickJitForLoops=0` | right |
| `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>` (runtimeconfig) | right |
| `DOTNET_TieredPGO=0` | WRONG |
| `DOTNET_EnableHWIntrinsic=0` | WRONG |
| `DOTNET_OSR_HitLimit=0` | WRONG |
| `TC_OnStackReplacement` given in runtimeconfig.json's configProperties | WRONG (not read from there) |

## Showing the method was replaced on the stack

```
DOTNET_JitDisasmSummary=1 DOTNET_JitDisasm=Run DOTNET_JitStdOutFile=out.txt dotnet bin/Release/net10.0/jit-repro.dll
```

The summary:

```
JIT compiled Program:Run(float[],System.Numerics.Vector3) [Instrumented Tier0, IL size=287, code size=1684]
JIT compiled Program:Run(float[],System.Numerics.Vector3) [Tier1-OSR @0x83 with Synthesized PGO, IL size=287, code size=916]
```

In the Tier1-OSR code (its own frame is 0xA0 bytes, so these slots are the Tier0 frame's), straight after the call to
`Get`, whose return buffer is at `fp+0x18`:

```
ldr     q0, [fp, #0x18]      ; centre (12 bytes) and 4 more
str     q0, [fp, #0x230]     ; centre -> 0x230..0x23C
ldr     q0, [fp, #0x24]      ; box.Min
mov     xip1, #536
str     q0, [fp, xip1]       ; box.Min -> 0x218 (16 bytes)
ldr     q0, [fp, #0x30]      ; box.Max (12 bytes) and the 4 bytes after the return buffer
mov     xip1, #548
str     q0, [fp, xip1]       ; box.Max -> 0x224..0x234: its last 4 bytes overwrite centre.X at 0x230
```

## Bug report (ready to file)

**Title:** JIT: Tier1-OSR code on arm64 stores a struct's trailing Vector3 field with a 16-byte store, overwriting the next local

**Description.** On osx-arm64 with .NET 10.0.11, a method that is replaced by its OSR version part way through a loop
computes wrong values afterwards: a `Vector3` local's X is overwritten. In the OSR code, after a call returning
`(Vector3 Centre, Box Box)` where `Box` is `readonly record struct Box(Vector3 Min, Vector3 Max)` (24 bytes), the
deconstructed locals are spilled to their homes in the Tier0 frame, `box` immediately below `centre`. `box.Max`, at
offset 12 of 24, is copied with a 16-byte `ldr q`/`str q`, so its last 4 bytes land on `centre.X`, which was stored
first. It looks as if the promoted SIMD12 field is given the padded 16-byte treatment of a standalone SIMD12 local,
although its home is inside a struct with no padding after it.

**Repro.** `Program.cs` here (about 70 lines, no packages), `dotnet build -c Release`, run. Expected `centres' X 1 11 21`
in every pass; actual `1E-45 1E-45 1E-45`.

**Works around it:** `DOTNET_TC_OnStackReplacement=0`, `DOTNET_TieredCompilation=0`, or
`TieredCompilationQuickJitForLoops=false`. Not affected by `DOTNET_TieredPGO=0` or `DOTNET_EnableHWIntrinsic=0`.

**Regression?** Not checked against .NET 8 or 9.

**Configuration.** .NET SDK 10.0.400, runtime 10.0.11, macOS 26.6.2, Apple M1 Pro (arm64).

**How it was found.** In a CAD application, a face's area-weighted centre computed in a helper and returned with the
face's bounds; from the fourth call of the enclosing method in a process, every face's centre had X = 0.
