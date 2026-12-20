### Fixed

- **A shell (hollow solid) the kernel made as its input is built, or refused saying so** (kernel decisions 98501, 98502).
  Where the kernel's thick solid came out as the input itself (as many faces, the same volume), Kerf.Modeling's check
  refused it as `kerf.invalid-result` ("hollowed inwards it must hold less"). The kernel now makes it again with the
  rolling faces fitted more closely, which on OCCT's CHE900 part gives the 5 mm wall asked for; where that fails too it
  refuses with `offset.failed`, saying the offset was left out (after `offset.faces-meet` where faces meet).
