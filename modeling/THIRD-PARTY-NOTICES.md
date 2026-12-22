# Third-party notices

Kerf.Modeling is derived from build123d (the build123d contributors), ported to C# and redesigned for .NET. It isn't
build123d and isn't endorsed by its authors. Its package ships no native libraries: it runs on Kerf.Kernel, a package
dependency under its own licence. The full licence texts are in [licenses/](licenses), which the package carries too.

## build123d

- **What:** the Python library this is derived from. The .NET code follows its design and algorithms; its API is
  redesigned for .NET.
- **Source:** https://github.com/gumyr/build123d
- **Licence:** Apache License 2.0, copyright the build123d contributors (its NOTICE is in [NOTICE](NOTICE)).
  See [licenses/build123d-Apache-2.0.txt](licenses/build123d-Apache-2.0.txt).

## Kerf.Kernel (derived from Open CASCADE Technology 8.0.1)

- **What:** the geometry kernel, the `Kerf.Kernel.*` packages this package depends on (the repository's `kernel`
  folder). It isn't shipped in this package.
- **Licence:** GNU Lesser General Public License 2.1 with the Open CASCADE exception, as OCCT's, copyright Open CASCADE
  SAS and the Kerf contributors. See [licenses/OCCT-LGPL-2.1.txt](licenses/OCCT-LGPL-2.1.txt) and
  [licenses/OCCT-LGPL-exception.txt](licenses/OCCT-LGPL-exception.txt).

Kerf.Kernel's `Kerf.Kernel.ModelingAlgorithms` package carries the default font for `Text`, Liberation Sans 2.1.5
(SIL Open Font License 1.1); its notice and licence are in that package's THIRD-PARTY-NOTICES.md. This package carries
no font.

Until unit 10B the package could also be built on native OCCT and FreeType, whose libraries it then shipped. That
backend is gone, and so is FreeType's licence from this package; the 0.1.0 previews that shipped FreeType carry it.


## Test data (in the repository's tests, not in any package)

### NIST CTC-05

- **What:** `tests/Kerf.Modeling.Tests/Reference/Nist/nist_ctc_05_asme1_rd.stp`, the geometry-only STEP file (AP203) of
  Combined Test Case 5 from NIST's MBE PMI Validation and Conformance Testing Project, unchanged (SHA-256
  `5140b8f41fa1d0a069ea978e28c92a597f47220d0a11e667b79ff5f7c7243b86`). A test fixture for STEP import, boxes and meshing.
- **Source:** the National Institute of Standards and Technology (NIST),
  https://www.nist.gov/ctl/smart-connected-systems-division/smart-connected-manufacturing-systems-group/mbe-pmi-0
  ("STEP AP242 and AP203 files", https://www.nist.gov/document/nist-pmi-step-files).
- **Terms**, as that page gives them: "The test cases, CAD models, and STEP files can be used without any
  restrictions. Their use in other software or hardware products does not imply a recommendation or endorsement of those
  products by NIST. We would appreciate acknowledgement if any of the test cases, CAD models, STEP files, or screenshots
  of the models are used, however, the use of the NIST logo seen at the top of this page is not allowed in promotional
  materials."
- **Acknowledgement:** the CTC-05 test case and STEP file are courtesy of NIST. Kerf isn't endorsed by NIST and uses no
  NIST logo.
