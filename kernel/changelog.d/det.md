### Changed

- **No result change: the pipe case pipe3 9 gives one result in every order** (decision 93601). It had been reported as
  depending on which operations ran before it in the same process; measured, it doesn't: run first, after every earlier
  recorded case, in reverse order or on eight threads, its result is the same, byte for byte, the exact lines Kerf keeps
  where OCCT's fits miss their tolerance (decision 2793). A new test runs all 270 recorded pipe cases forward, in reverse
  and in parallel and compares them byte for byte.
- **Five internal routines' shared empty lists now refuse to grow** (decision 93602), so a caller adding to one fails at
  once rather than leaking the items into every later call. No caller did; no result changes.
