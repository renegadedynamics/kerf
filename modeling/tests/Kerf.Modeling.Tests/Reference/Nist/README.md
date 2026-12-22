# NIST test data

`nist_ctc_05_asme1_rd.stp` is NIST's CTC-05 (Combined Test Case 5), geometry only (AP203), from the NIST MBE PMI
Validation and Conformance Testing Project, unchanged (SHA-256
`5140b8f41fa1d0a069ea978e28c92a597f47220d0a11e667b79ff5f7c7243b86`, 326,817 bytes). It came in
`NIST-PMI-STEP-Files.zip`, folder `AP203 geometry only`, from https://www.nist.gov/document/nist-pmi-step-files,
downloaded on 1 December 2026.

Acknowledgement, as NIST asks: the test case, CAD model and STEP file are from the National Institute of Standards and
Technology (NIST), https://www.nist.gov/ctl/smart-connected-systems-division/smart-connected-manufacturing-systems-group/mbe-pmi-0.
NIST's terms: "The test cases, CAD models, and STEP files can be used without any restrictions. Their use in other
software or hardware products does not imply a recommendation or endorsement of those products by NIST." Kerf isn't
endorsed by NIST, and doesn't use NIST's logo.

Why this file: at 327 KB it is modest, and its one solid has every kind of face Kerf's boxes and mesher take differently
(planes, cylinders, cones, spheres, tori and B-splines), with a free surface beside it, a declared unit (inches) and
an assembly of a solid, a shell and wireframe. `ExternalStepCorpusTests` reads it.
