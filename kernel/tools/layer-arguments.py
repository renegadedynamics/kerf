#!/usr/bin/env python3
# Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
"""
Makes every argument exception the layers over the kernel (Kerf.Modeling, Kerf.Sketching) throw their own (decision 91052),
and their tests assert it as Kerf's checked precondition. Safe to run again: it changes only what is still .NET's.

  python kernel/tools/layer-arguments.py [--check]

Sources (modeling/src/Kerf.Modeling, sketching/src/Kerf.Sketching):
  new [System.]ArgumentException(              -> new LayerArgumentException(
  new [System.]ArgumentOutOfRangeException(    -> new LayerArgumentOutOfRangeException(
  new [System.]ArgumentNullException(          -> new LayerArgumentNullException(
  [System.]ArgumentNullException.ThrowIf…(     -> LayerArgumentNullException.ThrowIf…(
  [System.]ArgumentOutOfRangeException.ThrowIf…( -> LayerArgumentOutOfRangeException.ThrowIf…(
  ArgumentException M() => new(               -> ArgumentException M() => new LayerArgumentException(
  (a catch, an `is`, a `when` filter, a cref: untouched; the new types derive from .NET's, so those still match)
  Not rewritten: a block-bodied member's `return new(...)` and a field's `= new(...)` of .NET's type. The analyzer KERF0004
  (an error in both layers) is the backstop for those and for any form this doesn't know: the build fails on each, to be
  written as the layer's type by hand.
Tests (modeling/tests/Kerf.Modeling.Tests, sketching/tests/Kerf.Sketching.Tests):
  Assert.Throws<ArgumentException>(            -> KerfAssert.Throws<ArgumentException>(   (and the two kin)
  except on a line marked "// .NET's own", where the test means .NET's exact type.
With --check, changes nothing and exits 1 if anything would change (and lists it).
"""

import os
import re
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
SOURCES = ["modeling/src/Kerf.Modeling", "sketching/src/Kerf.Sketching"]
TESTS = ["modeling/tests/Kerf.Modeling.Tests", "sketching/tests/Kerf.Sketching.Tests"]
SKIP_FILES = {"LayerArgumentErrors.cs"}

# Not preceded by a word character or a dot (so LayerArgumentException and Foo.ArgumentException stay), optionally System.
CREATION = re.compile(r"(?<![\w.])new(\s+)(?:global::)?(?:System\.)?Argument(OutOfRange|Null)?Exception(?=\s*\()")
# A member declared as returning .NET's type that makes it target-typed: `ArgumentException NoVolume() => new(...)`
TARGET_TYPED = re.compile(r"(?<![\w.])(?:System\.)?Argument(OutOfRange|Null)?Exception(\s+\w+\([^()]*\)\s*=>\s*)new\(")
HELPER = re.compile(r"(?<![\w.])(?:global::)?(?:System\.)?Argument(OutOfRange|Null)Exception\.ThrowIf(\w+)(?=\s*\()")
ASSERT = re.compile(r"(?<![\w.])Assert\.Throws<(?:System\.)?Argument(OutOfRange|Null)?Exception>(?=\s*\()")
DOTNET_OWN = "// .NET's own"


def swap_source(text):
    text = CREATION.sub(lambda m: f"new{m.group(1)}LayerArgument{m.group(2) or ''}Exception", text)
    text = TARGET_TYPED.sub(lambda m: f"Argument{m.group(1) or ''}Exception{m.group(2)}new LayerArgument{m.group(1) or ''}Exception(", text)
    return HELPER.sub(lambda m: f"LayerArgument{m.group(1)}Exception.ThrowIf{m.group(2)}", text)


def swap_test(text):
    lines = text.split("\n")
    for i, line in enumerate(lines):
        if DOTNET_OWN not in line:
            lines[i] = ASSERT.sub(lambda m: f"KerfAssert.Throws<Argument{m.group(1) or ''}Exception>", line)
    return "\n".join(lines)


def files(folders):
    for folder in folders:
        for directory, subdirectories, names in os.walk(os.path.join(ROOT, folder)):
            subdirectories[:] = [d for d in subdirectories if d not in ("bin", "obj")]
            for name in sorted(names):
                if name.endswith(".cs") and name not in SKIP_FILES:
                    yield os.path.join(directory, name)


def main():
    check = "--check" in sys.argv[1:]
    changed = []
    for folders, swap in ((SOURCES, swap_source), (TESTS, swap_test)):
        for path in files(folders):
            with open(path, encoding="utf-8", newline="") as f:
                text = f.read()
            swapped = swap(text)
            if swapped != text:
                changed.append(os.path.relpath(path, ROOT).replace(os.sep, "/"))
                if not check:
                    with open(path, "w", encoding="utf-8", newline="") as f:
                        f.write(swapped)
    for path in changed:
        print(("would change " if check else "changed ") + path)
    print(f"{len(changed)} files {'to change' if check else 'changed'}")
    return 1 if check and changed else 0


if __name__ == "__main__":
    sys.exit(main())
