# build123d's examples, ported

The tests in this folder are ports to Kerf.Modeling's C# API of models from build123d 0.13.0
(https://github.com/gumyr/build123d, taken from its source distribution on PyPI, `build123d-0.13.0.tar.gz`, SHA-256
`97c5577a777ff7219714b10f70f253c7109e84bb3ec621eea5d4597b4c7656b4`):

- the examples gallery (`docs/examples_1.rst`, `examples/*.py`), copyright the build123d contributors;
- the Too Tall Toby tutorials (`docs/tttt.rst`, `docs/assets/ttt/*.py`), whose drawings Too Tall Toby
  (https://www.tootalltoby.com) gave to build123d. Their scripts carry no notice of their own.

The originals' own copyright notices, as their headers give them (each example's builder-mode file carries the
header; its algebra-mode twin, where it was the one ported, carries none of its own):

| Ported from | Notice |
|---|---|
| `examples/toy_truck.py` | Copyright 2025 Gumyr |
| `examples/cast_bearing_unit.py` | Copyright 2025 Gumyr |
| `examples/platonic_solids.py` | Copyright 2024 Gumyr |
| `examples/tea_cup.py`, `tea_cup_algebra.py` | Copyright 2023 Gumyr |
| `examples/boxes_on_faces.py`, `boxes_on_faces_algebra.py` | Copyright 2023 Gumyr |
| `examples/intersecting_pipes.py` | Copyright 2022 Gumyr |
| `examples/vase.py`, `vase_algebra.py` | Copyright 2022 Gumyr |
| `examples/key_cap.py`, `key_cap_algebra.py` | Copyright 2022 Gumyr |
| `examples/heat_exchanger.py`, `heat_exchanger_algebra.py` | Copyright 2022 Gumyr |
| `examples/lego.py`, `lego_algebra.py` | Copyright 2022 Gumyr |
| `examples/pillow_block.py`, `pillow_block_algebra.py` | Copyright 2022 Gumyr |
| `examples/din_rail.py`, `din_rail_algebra.py` | Copyright 2022 Gumyr |
| `examples/loft.py`, `loft_algebra.py` | Copyright 2022 Gumyr |
| `examples/handle.py`, `handle_algebra.py` | Copyright 2022 Gumyr |
| `examples/pegboard_j_hook.py`, `pegboard_j_hook_algebra.py` | Copyright 2022 jdegenstein |
| `examples/circuit_board.py`, `circuit_board_algebra.py` | authors: Gumyr; licence Apache-2.0 (no copyright line) |
| `examples/multiple_workplanes_algebra.py`, `examples/spring.py`, `docs/assets/ttt/*.py` | none of their own; build123d's (below) |

Everything else is copyright the build123d contributors.

build123d is licensed under the Apache License, Version 2.0; its licence is in
[modeling/licenses/build123d-Apache-2.0.txt](../../../../licenses/build123d-Apache-2.0.txt) and its NOTICE in
[modeling/NOTICE](../../../../NOTICE). The ports are changed from the originals: rewritten from Python's builder mode
into Kerf's algebra mode, with comments of our own, and with the volumes checked against figures worked out
independently (`Independent.cs`) instead of the scripts' own assertions.
