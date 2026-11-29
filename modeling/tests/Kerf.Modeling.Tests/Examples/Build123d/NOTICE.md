# build123d's examples, ported

The tests in this folder are ports to Kerf.Modeling's C# API of models from build123d 0.13.0
(https://github.com/gumyr/build123d, taken from its source distribution on PyPI, `build123d-0.13.0.tar.gz`, SHA-256
`97c5577a777ff7219714b10f70f253c7109e84bb3ec621eea5d4597b4c7656b4`):

- the examples gallery (`docs/examples_1.rst`, `examples/*.py`), copyright the build123d contributors;
- the Too Tall Toby tutorials (`docs/tttt.rst`, `docs/assets/ttt/*.py`), whose drawings Too Tall Toby
  (https://www.tootalltoby.com) gave to build123d; the toy truck and the sheet-metal hanger are by Gumyr.

build123d is licensed under the Apache License, Version 2.0; its licence is in
[modeling/licenses/build123d-Apache-2.0.txt](../../../../licenses/build123d-Apache-2.0.txt) and its NOTICE in
[modeling/NOTICE](../../../../NOTICE). The ports are changed from the originals: rewritten from Python's builder mode
into Kerf's algebra mode, with comments of our own, and with the volumes checked against figures worked out
independently (`Independent.cs`) instead of the scripts' own assertions.
