// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The port's sweep surfaces against native OCCT's, recorded by tools/sweeprec (unit 5L2): GeomFill_Pipe in all its
/// constructions, GeomFill_Sweep with EvolvedSection, the NSections law, CircularBlendFunc, SweepSectionGenerator and
/// the GeomFill package functions, on the generator's random inputs. Every double is compared bit for bit, as text.
/// </summary>
public class GeomFill_SweepNativeTests(ITestOutputHelper output)
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // sweep-evolved 10: CASE sweep-evolved 10 IN 3fb814cc24000000,3fff246d92efed58,3ffa2439069f96b4 3 1 4 SWEEP 1
        // 3f1a36e2eb1c432d 0 0 0 0 SURF Geom_BSplineSurface 0000000000000000 4000000000000000 0000000000000000
        // 4000000000000000 BS 3 7 6 14 3 3 0 0 0 0 UK 0000000000000000x4 3ff0000000000000x2 4000000000000000x4 VK
        // 0000000000000000x8 3ff0000000000000x6 4000000000000000x8 PR 876074ef84118606
        // 3fd5daa093ce25c0,40048e48de04ab8e,3ffbc28ff2f47cf4 403db8a5509c8e46,bff5b5b2d6ab6718,3fe48063056fa94c GRID
        // 3fd5daa093ce25c0,40048e48de04ab8e,3ffbc28ff2f47cf4 4021d172dd165422,bfb79eb243a490ac,3fb218f5c5e17bd1
        // 402d439d5f01e14e,bfe969bb6cb42498,bfe9f8d02fb51839 40347db65e8ff3aa,bfdb7b6702cc3152,bfe006919d3b5a32
        // 403d677702c8c4fe,3fc5110570a56af8,3ff7447c024324c6 3fce607029f10ada,400058fb3e66b0d2,400145a9ee084b73
        // 4021ea9642bff0d4,bfe55f5bfaa5be51,3fe00df185fe4688 402d6ba2f0441ccc,bff791bd803b98a2,bfd4c55bd5948a72
        // 403473645787fde6,bff333c6cb6a2684,3fa7da5e915afb14 403d4eca153bb2f7,bfe4c4be9f007966,400025ecb83cb15e
        // 3fba943982aab73a,3ffac2e827cfcb90,40015376dfdaaa12 4021cea6a4b3865c,bff13a7c241df542,3fdfaffca2e9f8b5
        // 402d712f0a7eb67a,bfff4dc26423da88,bfd60e8ac885c3cc 40347bdce2e8c326,bffbe8ad7946b05a,3f98ce01724a493c
        // 403d59f136ee23d6,bff387a5b534b922,3ffff3019d8e9e61 bf9908d9dde6b677,3ff8155858ad71c8,3ffd67e4dd4c40a0
        // 40218e5527c8df82,bff43c843db47924,3fc1fd30ac3cce07 402d5a0381cc13a4,c00170ae03e62ba2,bfe87df34893cf2e
        // 40349185176137ae,bfffda33d4a83971,bfdcb07ad51eccfc 403d7f4f27548896,bff79ef6e9c35dc2,3ff830be453c869f
        // bfbf75aee7c22000,3ff947a59c97dec9,3ff3a061f9d80832 402134abef6b3d47,bff304f06989d2fa,bfe031d3e009cf8d
        // 402d29953ee8d5b2,c000bd53eb0dafb2,bff851c41ef9c779 4034b0ad54b8fd3f,bffe1f69041bede4,bff4bbf879c0f13f
        // 403db8a5509c8e46,bff5b5b2d6ab6718,3fe48063056fa94c R1 Geom2d_TrimmedCurve 0000000000000000 4000000000000000
        // 0000000000000000,0000000000000000 0000000000000000,3fe0000000000000 0000000000000000,3ff0000000000000
        // 0000000000000000,3ff8000000000000 0000000000000000,4000000000000000 R2 Geom2d_TrimmedCurve 0000000000000000
        // 4000000000000000 4000000000000000,0000000000000000 4000000000000000,3fe0000000000000
        // 4000000000000000,3ff0000000000000 4000000000000000,3ff8000000000000 4000000000000000,4000000000000000 ER
        // 0000000000000000 0000000000000000 -- CASE sweep-evolved 10 IN 3fb814cc24000000,3fff246d92efed58,3ffa2439069f96b4 3 1
        // 4 SWEEP 1 3f089b2f9420f765 0 0 0 0 SURF Geom_BSplineSurface 0000000000000000 4000000000000000 0000000000000000
        // 4000000000000000 BS 3 7 5 15 3 3 0 0 0 0 UK 0000000000000000x4 3ff0000000000000x1 4000000000000000x4 VK
        // 0000000000000000x8 3ff0000000000000x7 4000000000000000x8 PR e1960c111335848e
        // 3fd5daa093ce25e0,40048e48de04ab8c,3ffbc28ff2f47cf1 403db8a5509c8e47,bff5b5b2d6ab671c,3fe48063056fa956 GRID
        // 3fd5daa093ce25e0,40048e48de04ab8c,3ffbc28ff2f47cf1 4021f299f13cb750,bfb72a0a01977d6a,3fb0128cee11105a
        // 402d439d5f01e14e,bfe969bb6cb42499,bfe9f8d02fb51833 40347db65e8ff3ac,bfdb7b6702cc3156,bfe006919d3b5a32
        // 403d677702c8c4ff,3fc5110570a56ae4,3ff7447c024324c5 3fce607029f10ae8,400058fb3e66b0d0,400145a9ee084b72
        // 4021d32c67251828,bfe569a85ef1cc7e,3fe03bb54d6fe4d5 402d6ba2f0441cd1,bff791bd803b989f,bfd4c55bd5948a5c
        // 403473645787fde8,bff333c6cb6a2684,3fa7da5e915afaf8 403d4eca153bb2fa,bfe4c4be9f00796a,400025ecb83cb15f
        // 3fba943982aab800,3ffac2e827cfcb8e,40015376dfdaaa12 40219fbfbeae5767,bff144ccc06be231,3fe033ab5f2a82a0
        // 402d712f0a7eb674,bfff4dc26423da8e,bfd60e8ac885c3c6 40347bdce2e8c326,bffbe8ad7946b05c,3f98ce01724a48a8
        // 403d59f136ee23d7,bff387a5b534b925,3ffff3019d8e9e62 bf9908d9dde6afc0,3ff8155858ad71c6,3ffd67e4dd4c40a1
        // 402167651b30bbcf,bff445147572b8e4,3fc32da018ab6b7f 402d5a0381cc13a9,c00170ae03e62ba6,bfe87df34893cf2e
        // 40349185176137ac,bfffda33d4a83973,bfdcb07ad51ecd01 403d7f4f27548897,bff79ef6e9c35dc5,3ff830be453c86a2
        // bfbf75aee7c21d80,3ff947a59c97dec5,3ff3a061f9d80832 402134ae9291613e,bff304efd50e7d92,bfe031d907b48fe4
        // 402d29953ee8d5bb,c000bd53eb0dafb2,bff851c41ef9c777 4034b0ad54b8fd3e,bffe1f69041bede8,bff4bbf879c0f13e
        // 403db8a5509c8e47,bff5b5b2d6ab671c,3fe48063056fa956 R1 Geom2d_TrimmedCurve 0000000000000000 4000000000000000
        // 0000000000000000,0000000000000000 0000000000000000,3fe0000000000000 0000000000000000,3ff0000000000000
        // 0000000000000000,3ff8000000000000 0000000000000000,4000000000000000 R2 Geom2d_TrimmedCurve 0000000000000000
        // 4000000000000000 4000000000000000,0000000000000000 4000000000000000,3fe0000000000000
        // 4000000000000000,3ff0000000000000 4000000000000000,3ff8000000000000 4000000000000000,4000000000000000 ER
        // 0000000000000000 0000000000000000
        ["1230169EE7409D87"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): sweep-evolved 10:",
        // sweep-evolved 11: CASE sweep-evolved 11 IN bffa34c8bf400000,c0023ee7d2e19691,3ff8e6b98f785a98 4 1 2 SWEEP 1
        // 3f1a36e2eb1c432d 0 0 0 0 SURF Geom_BSplineSurface 0000000000000000 401c000000000000 0000000000000000
        // 4008000000000000 BS 14 14 80 28 7 3 0 0 0 0 UK 0000000000000000x15 3ff0000000000000x13 4008000000000000x13
        // 4010000000000000x13 4014000000000000x13 4018000000000000x13 401c000000000000x15 VK 0000000000000000x15
        // 3ff0000000000000x13 4008000000000000x15 PR 970be1a4b8779d6b bff8702bedf478a8,c00787efc15924f0,3ff0977f093e2fb4
        // 40434823ac312bdb,3ffee698eedc7b2b,c008f4518323b59f GRID bff8702bedf478a8,c00787efc15924f0,3ff0977f093e2fb4
        // 402b29fa29cee971,bff3f7f783bf77fc,3fe74beb6c8fad05 40359d76bcec28da,c00485dde0029be0,3fedfeaf44946260
        // 403ce3c08202ae07,bfe686ddc603e29d,bfe5bcbf42292972 40434823ac312bdf,3ffee698eedc7aff,c008f4518323b5ab
        // bffc4bde7d3ace87,bffcbd3b8debd7e2,3febd17d999d2f18 402b897fbcf00cad,bfc2124264883538,3fe245e56e2bd7fe
        // 403594672f3c8048,bff7372b3d24cefa,3fe95bb35cbdac74 403c867232e09624,3fd4ecb2ab6b92c5,bfe86c2e97650daa
        // 404326cf5d724a74,4007b1e7ba5117c7,c009cd8b4244bf02 bffc3462d7c5a2a8,bff87fa5b3e31849,40013ea5c8bb9e08
        // 402bcce337bcc259,3fb159180653cc75,3ffd74472a47785a 4035b04988003f46,bff37b1f1ad5c77f,40001fbc75a77c5f
        // 403cc37e32f98945,3fe283ebf5be6cad,3fd9e6f87d5c8356 4043428edbb37e6e,40099efe0bd4c6ee,c000ab999bc7bac8
        // bff7e5229df7570e,c0065f4f151034ee,40033a0282b6d127 402aef51d262e46c,bff152edeeda1c6a,40006dcd03c3b518
        // 4035bbb65ee8c2f0,c00399c1a6dbb9e0,4001e0f6479baa5a 403d2e7d02b61477,bfe1eaa4d4681397,3fe1b5aaa65ae62a
        // 4043690eb6f74af8,400083141ec671d8,bffe95f3a882abcf bff8702bedf47878,c00787efc15924f2,3ff0977f093e2fb4
        // 402b29fa29cee978,bff3f7f783bf7802,3fe74beb6c8fad00 40359d76bcec28d9,c00485dde0029bec,3fedfeaf4494621e
        // 403ce3c08202ae0c,bfe686ddc603e318,bfe5bcbf422929be 40434823ac312bdb,3ffee698eedc7b2b,c008f4518323b59f R1
        // Geom2d_TrimmedCurve 0000000000000000 4008000000000000 0000000000000000,0000000000000000
        // 0000000000000000,3fe8000000000000 0000000000000000,3ff8000000000000 0000000000000000,4002000000000000
        // 0000000000000000,4008000000000000 R2 Geom2d_TrimmedCurve 0000000000000000 4008000000000000
        // 401c000000000000,0000000000000000 401c000000000000,3fe8000000000000 401c000000000000,3ff8000000000000
        // 401c000000000000,4002000000000000 401c000000000000,4008000000000000 ER 0000000000000000 0000000000000000 -- CASE
        // sweep-evolved 11 IN bffa34c8bf400000,c0023ee7d2e19691,3ff8e6b98f785a98 4 1 2 SWEEP 1 3f088cd92d1796f9 0 0 0 0 SURF
        // Geom_BSplineSurface 0000000000000000 401c000000000000 0000000000000000 4008000000000000 BS 3 7 7 22 8 4 1 0 0 0 UK
        // 0000000000000000x1 3ff0000000000000x1 4000000000000000x1 4008000000000000x1 4010000000000000x1 4014000000000000x1
        // 4018000000000000x1 401c000000000000x1 VK 0000000000000000x8 3ff0000000000000x7 4000000000000000x7 4008000000000000x8
        // PR ba0f0c17fb70892d bff764f582324640,c008bda4cdd506ac,3ffc73580f714bbc
        // 40437076c97153d0,4000becce6d3c6f0,bffa3fb173d45d7c GRID bff8702bedf47898,c00787efc15924f0,3ff0977f093e2fb2
        // 402b6514be2fab2b,bff4911d94ac992a,3fe7a76266cd24a3 40359d9eab00bede,c0048911f40b913e,3fee04a932e17e9e
        // 403ce476ad61b270,bfe69aec100c76e7,bfe5b4e510e64670 40434823ac312bde,3ffee698eedc7aef,c008f4518323b5a5
        // bffc4bde75e09d10,bffcbd3bb2247381,3febd17d98643ac8 402b932af2d1759e,bfc2dab18d57491e,3fe254dbe6b993ca
        // 403595140b1e5222,bff739f3b143c95e,3fe95c4b3dcbcaf8 403c86ea671951d3,3fd4c14b71704c3c,bfe862d2f32a5406
        // 404326cf611d9ae6,4007b1e6a8d3cdbe,c009cd8b51c93a34 bffc3462d7c5a287,bff87fa5b3e3184a,40013ea5c8bb9e08
        // 402b8a49baad9543,3fbc223ceb403c2f,3ffd40bee519256e 4035b0cc0f23d3f8,bff37f160edeb20e,4000205203f2d8e2
        // 403cc409fcd388ee,3fe26ea4a1a54cea,3fd9f8d7e95ce7c0 4043428edbb37e6d,40099efe0bd4c6fc,c000ab999bc7bac5
        // bff7e5229df75701,c0065f4f151034ee,40033a0282b6d12d 402b56714464d546,bff25e23aab09a8e,400095b27a1e7a5c
        // 4035bba29c4f38c4,c0039dca2f94711d,4001e31184b553d8 403d2f4eefaaef01,bfe1fe14afb6880c,3fe1bce6c98ef16e
        // 4043690eb6f74afc,400083141ec671d0,bffe95f3a882abb3 bff8702bedf47898,c00787efc15924f0,3ff0977f093e2fb2
        // 402b6514be2fab2b,bff4911d94ac992a,3fe7a76266cd24a3 40359d9eab00bede,c0048911f40b913e,3fee04a932e17e9e
        // 403ce476ad61b270,bfe69aec100c76e7,bfe5b4e510e64670 40434823ac312bde,3ffee698eedc7aef,c008f4518323b5a5 R1
        // Geom2d_TrimmedCurve 0000000000000000 4008000000000000 0000000000000000,0000000000000000
        // 0000000000000000,3fe8000000000000 0000000000000000,3ff8000000000000 0000000000000000,4002000000000000
        // 0000000000000000,4008000000000000 R2 Geom2d_TrimmedCurve 0000000000000000 4008000000000000
        // 401c000000000000,0000000000000000 401c000000000000,3fe8000000000000 401c000000000000,3ff8000000000000
        // 401c000000000000,4002000000000000 401c000000000000,4008000000000000 ER 0000000000000000 0000000000000000
        ["5A23C9F17AA21357"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): sweep-evolved 11:",
        // sweep-evolved 25: CASE sweep-evolved 25 IN bffe29f5d3800000,bfc2207b9b81ee2c,bfdd8f46394dd026 0 0 4 SWEEP 1
        // 3f1a36e2eb1c432d 0 0 0 0 SURF Geom_BSplineSurface 0000000000000000 401921fb54442d18 0000000000000000
        // 4000000000000000 BS 14 10 15 128 2 15 0 0 0 0 UK 0000000000000000x15 401921fb54442d18x15 VK 0000000000000000x11
        // 3fd999999999999ax9 3fe8428b3a38363ax9 3fee284ea8ebb662x9 3ff0000000000000x9 3ff2475a87a90e64x9 3ff3bbbf44038fb5x9
        // 3ff41b79b49094ecx9 3ff477d2e419d0eex9 3ff4e654a439c702x9 3ff57abaa3d2deb6x9 3ff64cebe6ae00a4x9 3ff77d151d5ce919x9
        // 3ff937928ed8c21ax9 4000000000000000x11 PR 3d28759ac36b3318 bffcfeb3b0935648,bff9910f2de47036,bfd89dd7b933e696
        // 4043bfcd8a6bf941,bff0547df4ac71c0,3fc63ed9cdc9652a GRID bffcfeb3b0935648,bff9910f2de47036,bfd89dd7b933e696
        // 40267ef20e3bef46,bff2f97ea2fa09c6,3fce90a5ac05f98d 4033ca737e65a1b9,bff3a12b7208a388,3fceb5666a2a253e
        // 403c6e0b927f5c76,bff1c6dda342fe46,bfabc2b931ee2f50 4043bfcd8a6bf93d,bff0547df4ac71bd,3fc63ed9cdc965a4
        // bffcee8508ff71cc,bfcba72412e25238,bffeb093a9b775c8 402694a8e78b9e38,3fcb0a779d40ce8e,bff538212dc48da8
        // 4033bba9483d9d8c,3fd29982291513cc,bff509d9e911ca66 403c59b50179c444,3fd94a769cd3aad8,bffb8bae4ab4d68b
        // 4043cfe7b2ab41bd,3fe05769c5b8fd80,bff839b9355a1c1c bfff5537f16b0988,3ff508efe339d2ac,bfe1405a521e25f2
        // 4026732a7b24ee60,3ffc71f01e9768aa,3fb2121759f7a1f8 4033c44e5ed9867e,3ffd8f8b169f9880,3fca07cdc2810c7f
        // 403c5b43cf2310b7,400084fbbb44cb98,bfcb54b37a2e86eb 4043c2a58791efe2,4001a2b1105b5670,3f8e59e64aa09e50
        // bfff64f86e947670,bfb1bceabf9327b8,3fefd2ca1081df95 40265d75ccba896e,3fd839a05c9d9584,3ffa2bd628184e86
        // 4033d319b68fee6a,3fd4fbc4ec61f1aa,3ffc219bfc92d977 403c6f9dd51896bf,3fe1ce4369c7f8ea,3ff7437a2c1bd959
        // 4043b28ad9537023,3fe5775fa1e3af64,3ffb3ec01660350a bffcfeb3b093564c,bff9910f2de4703c,bfd89dd7b933e6a2
        // 40267ef20e3bef48,bff2f97ea2fa09d0,3fce90a5ac05f8ee 4033ca737e65a1e4,bff3a12b7208a38f,3fceb5666a2a2626
        // 403c6e0b927f5c78,bff1c6dda342fe60,bfabc2b931ee3020 4043bfcd8a6bf941,bff0547df4ac71c0,3fc63ed9cdc9652a R1
        // Geom2d_TrimmedCurve 0000000000000000 4000000000000000 0000000000000000,0000000000000000
        // 0000000000000000,3fe0000000000000 0000000000000000,3ff0000000000000 0000000000000000,3ff8000000000000
        // 0000000000000000,4000000000000000 R2 Geom2d_TrimmedCurve 0000000000000000 4000000000000000
        // 401921fb54442d18,0000000000000000 401921fb54442d18,3fe0000000000000 401921fb54442d18,3ff0000000000000
        // 401921fb54442d18,3ff8000000000000 401921fb54442d18,4000000000000000 ER 0000000000000000 0000000000000000 -- CASE
        // sweep-evolved 25 IN bffe29f5d3800000,bfc2207b9b81ee2c,bfdd8f46394dd026 0 0 4 SWEEP 1 3f08c4855540df3b 0 0 0 0 SURF
        // Geom_BSplineSurface 0000000000000000 401921fb54442d18 0000000000000000 4000000000000000 BS 6 10 6 117 2 15 1 0 1 1
        // UK 0000000000000000x6 401921fb54442d18x6 VK 0000000000000000x11 3fd999999999999ax8 3fe8428b3a38363ax8
        // 3fee284ea8ebb662x8 3ff0000000000000x10 3ff2475a87a90e64x8 3ff3bbbf44038fb5x8 3ff41b79b49094ecx8 3ff477d2e419d0eex8
        // 3ff4e654a439c702x8 3ff57abaa3d2deb6x8 3ff64cebe6ae00a4x8 3ff77d151d5ce919x8 3ff937928ed8c21ax8 4000000000000000x11
        // PR 35846d01e6dc44fa bffcfeb3b0935650,bff9910f2de47036,bfd89dd7b933e6b3
        // 4043a768bf604410,bfec670b09acac90,4006c54177076ebc GRID bffcfeb3b0935650,bff9910f2de47037,bfd89dd7b933e6b3
        // 40267ef20e3bef42,bff2f97ea2fa09c8,3fce90a5ac05f94d 4033ca737e65a1fb,bff3a12b7208a3a8,3fceb5666a2a252c
        // 403c6e0b927f5c72,bff1c6dda342fe3e,bfabc2b931ee3030 4043bfcd8a6bf93e,bff0547df4ac71b5,3fc63ed9cdc96502
        // bffcee84edfb8c51,bfcba72683f0fed5,bffeb09571c948cc 402694a8ea3feb4a,3fcb0a752ea1356a,bff53822fee7cffd
        // 4033bba9475e032a,3fd29981295b07ca,bff509dbcca97c62 403c59b500db6c4e,3fd94a754abde827,bffb8bb03da6f934
        // 4043cfe7b3c91965,3fe05769196e8ef1,bff839bb2d4b381c bfff5537f66ca9a6,3ff508f04703f4ab,bfe1405a5cb3dccd
        // 4026732a7beb90be,3ffc71f0863349bd,3fb21217279237d8 4033c44e5ecc5e05,3ffd8f8b7ff4d41f,3fca07cdb87c97d8
        // 403c5b43cefce391,400084fbf22edffd,bfcb54b3a4c8de09 4043c2a5879806c3,4001a2b1479abacf,3f8e59e3917522c0
        // bfff64f884136f7c,bfb1bcecbda9d6a3,3fefd2cdac50d66c 40265d75cb2be72d,3fd8399fddf901a0,3ffa2bd802b06b57
        // 4033d319b77e0ac9,3fd4fbc41b9d0eb3,3ffc219de18bf136 403c6f9dd5e5b034,3fe1ce43254ffafc,3ff7437c253aa799
        // 4043b28ad82ee1e7,3fe5775f5a8cc4db,3ffb3ec214528067 bffcfeb3b0935650,bff9910f2de47037,bfd89dd7b933e6b3
        // 40267ef20e3bef42,bff2f97ea2fa09c8,3fce90a5ac05f94d 4033ca737e65a1fb,bff3a12b7208a3a8,3fceb5666a2a252c
        // 403c6e0b927f5c72,bff1c6dda342fe3e,bfabc2b931ee3030 4043bfcd8a6bf93e,bff0547df4ac71b5,3fc63ed9cdc96502 R1
        // Geom2d_TrimmedCurve 0000000000000000 4000000000000000 0000000000000000,0000000000000000
        // 0000000000000000,3fe0000000000000 0000000000000000,3ff0000000000000 0000000000000000,3ff8000000000000
        // 0000000000000000,4000000000000000 R2 Geom2d_TrimmedCurve 0000000000000000 4000000000000000
        // 401921fb54442d18,0000000000000000 401921fb54442d18,3fe0000000000000 401921fb54442d18,3ff0000000000000
        // 401921fb54442d18,3ff8000000000000 401921fb54442d18,4000000000000000 ER 0000000000000000 0000000000000000
        ["487CFDF508648497"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): sweep-evolved 25:",
        // sweep-evolved 26: CASE sweep-evolved 26 IN 3fd87fd2ad000000,400108d16390430a,bffcf1b7b1ffbedb 3 1 4 SWEEP 1
        // 3f1a36e2eb1c432d 0 0 0 0 SURF Geom_BSplineSurface 0000000000000000 4010000000000000 0000000000000000
        // 4008000000000000 BS 3 10 10 29 5 4 0 0 0 0 UK 0000000000000000x4 3ff0000000000000x2 4000000000000000x2
        // 4008000000000000x2 4010000000000000x4 VK 0000000000000000x11 3ff0000000000000x9 4000000000000000x9
        // 4008000000000000x11 PR 5dd1acc05df01cd2 3ff37283a625f12c,400855c506ab3ef0,c007382fe90ed69b
        // 4043b776c3c88ba2,bfe4fce26268a87c,bffd045c8f4b2dee GRID 3ff37283a625f12c,400855c506ab3ef0,c007382fe90ed69b
        // 40279b539f378f02,bff648bc1627179e,3fc34d703759a494 4032d6402835cf41,bfeb409e3c8564c7,bfeb84b264608484
        // 403a097325010350,bff47e15de95959e,3fe0d0f1aca32ba5 40433294ce102a8c,3ff551995b950bf6,c00600d02e9c2a7e
        // 3fe7ccb0148db819,4009df8e92ed3d85,bff527d864de07a7 4028c358dc0c01de,bff39addfab7dec3,3ff811d994dd42d6
        // 40327401ed0ecf63,bfea2e9d839d4d4c,3fe06f784e151cda 403a0220940b7499,bff4878076ab2537,3ffebd8711774a30
        // 404372f580b9759e,3ff6c21f07b68b84,bff8bdd4e03f885c 3fd32285327fa5f1,40070c88fd756460,bfe1cbd1c09a3728
        // 40297aa5185b5668,bff93c8dc6d9e7d7,4001067353b749f3 403237dd01ffe02a,bff3ce449c1e58fe,3ff2ac9ed336e5b1
        // 403a03e534cd1a34,bffb3548b2a701c0,4004d8ce4586bd2c 4043a0984b6594b0,3ff17992783b2901,bfef26783ac7a312
        // bfa8259c4f171542,400097f3f529ea7b,bfe5c89554be98d4 4029a9e3ccdb610f,c002df3de02aa8d0,3fff6c1715546fd7
        // 40322967c41a20df,c0001c602abea5f6,3ff0970de5c40d6e 403a0de8e458c111,c00382fc21304ca3,4004142151d90792
        // 4043b51ca4fd2036,3fdaff25079ed59c,bff166dc9d860349 bfd7801505ba9720,3fe7a2e3b69c3e4c,bff982f0a7258211
        // 40296be040a7fd2a,c00d277274fae26e,3ff179deae6dbac5 40323fe027ce461a,c009d53abb2860d8,3fcab646f88e179c
        // 403a20bcc965fa9b,c00ca38401947dbc,3ffb974d26f27be9 4043b776c3c88ba2,bfe4fce26268a87c,bffd045c8f4b2dee R1
        // Geom2d_TrimmedCurve 0000000000000000 4008000000000000 0000000000000000,0000000000000000
        // 0000000000000000,3fe8000000000000 0000000000000000,3ff8000000000000 0000000000000000,4002000000000000
        // 0000000000000000,4008000000000000 R2 Geom2d_TrimmedCurve 0000000000000000 4008000000000000
        // 4010000000000000,0000000000000000 4010000000000000,3fe8000000000000 4010000000000000,3ff8000000000000
        // 4010000000000000,4002000000000000 4010000000000000,4008000000000000 ER 0000000000000000 0000000000000000 -- CASE
        // sweep-evolved 26 IN 3fd87fd2ad000000,400108d16390430a,bffcf1b7b1ffbedb 3 1 4 SWEEP 1 3f194b09a5fb6ae8 0 0 0 0 SURF
        // Geom_BSplineSurface 0000000000000000 4010000000000000 0000000000000000 4008000000000000 BS 3 10 7 31 5 4 0 0 0 0 UK
        // 0000000000000000x4 3ff0000000000000x1 4000000000000000x1 4008000000000000x1 4010000000000000x4 VK
        // 0000000000000000x11 3ff0000000000000x10 4000000000000000x10 4008000000000000x11 PR ffe06ad718fb0ad7
        // 3ff37283a625f130,400855c506ab3eee,c007382fe90ed69d 4043b776c3c88ba0,bfe4fce26268a888,bffd045c8f4b2df6 GRID
        // 3ff37283a625f130,400855c506ab3eee,c007382fe90ed69d 402905fd4bdbe8de,bff3b49444e9049e,bfc082f9ae3cd10f
        // 40327dbb47d2d500,bfe9c39c67ccfc5d,bfef52cddc7d9819 403a09732501034f,bff47e15de95959d,3fe0d0f1aca32ba9
        // 40433294ce102a8e,3ff551995b950bf2,c00600d02e9c2a7b 3fe7ccb0148db7ca,4009df8e92ed3d83,bff527d864de07aa
        // 4029139fd63abdd2,bff308bd0269fef4,3ff7142a615798d4 40326cafb392fed8,bfea0f1a674db2b6,3fe01ee769c123b4
        // 403a0220713092d8,bff48782c6d77810,3ffebd8ae0e8cac3 404372f580b975a0,3ff6c21f07b68b83,bff8bdd4e03f885a
        // 3fd32285327fa5e0,40070c88fd756461,bfe1cbd1c09a3723 4028faa1ded89aea,bffa2593474937c6,4001d0b78bf78887
        // 403265b51498f9e1,bff430ee0a918729,3ff3a8dd97c76428 403a03e534cd1a32,bffb3548b2a701c0,4004d8ce4586bd2b
        // 4043a0984b6594b2,3ff17992783b2904,bfef26783ac7a31c bfa8259c4f1711ec,400097f3f529ea7e,bfe5c89554be98d6
        // 4028c17cb5d68951,c003b2c35e8fab3e,40012540d7a73f48 40326954abc47061,c0006129c86ee48c,3ff1f6c9a494a0de
        // 403a0de8e458c10e,c00382fc21304ca0,4004142151d90790 4043b51ca4fd2038,3fdaff25079ed594,bff166dc9d860353
        // bfd7801505ba9680,3fe7a2e3b69c3e5c,bff982f0a7258216 402862e582bee767,c00e189e4a477e0e,3ff4bf3b70bd7672
        // 403276b62e7257d9,c00a103c7c74a61a,3fd212063790cae4 403a20bcc965fa9a,c00ca38401947dbb,3ffb974d26f27be3
        // 4043b776c3c88ba0,bfe4fce26268a888,bffd045c8f4b2df6 R1 Geom2d_TrimmedCurve 0000000000000000 4008000000000000
        // 0000000000000000,0000000000000000 0000000000000000,3fe8000000000000 0000000000000000,3ff8000000000000
        // 0000000000000000,4002000000000000 0000000000000000,4008000000000000 R2 Geom2d_TrimmedCurve 0000000000000000
        // 4008000000000000 4010000000000000,0000000000000000 4010000000000000,3fe8000000000000
        // 4010000000000000,3ff8000000000000 4010000000000000,4002000000000000 4010000000000000,4008000000000000 ER
        // 0000000000000000 0000000000000000
        ["AEB7ABD00CCC0105"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): sweep-evolved 26:",
        // sweep-evolved 8: CASE sweep-evolved 8 IN bfdc4a20ec000000,bff99e728429efb4,3fdeb188f0c3b7d8 2 0 4 SWEEP 1
        // 3f1a36e2eb1c432d 0 0 0 0 SURF Geom_BSplineSurface 0000000000000000 40009724e2ec0000 0000000000000000
        // 4010000000000000 BS 3 14 4 210 2 17 0 0 0 0 UK 0000000000000000x4 40009724e2ec0000x4 VK 0000000000000000x15
        // 3fe8fcabceb2a471x13 3febab2343737660x13 3fed21abec7f2260x13 3fee6992a0af6a85x13 3feec65827ce83a2x13
        // 3fef953db7bd55f3x13 3ff0000000000000x13 3ff0cfe79e790398x13 3ff19fcf3cf20730x13 3ff33f9e79e40e5fx13
        // 3ff67f3cf3c81cbex13 3ffce5a35a2e8324x13 4000000000000000x13 400421c712c96f49x13 4008000000000000x13
        // 4010000000000000x15 PR e45c28a10fdc67d9 bfe4a7af87c55820,bff32814c4f03991,bfd053d8a9437dd0
        // 404eff18fc742ee8,bfa3334d0a490888,bfe5a940a6145cb5 GRID bfe4a7af87c55820,bff32814c4f03991,bfd053d8a9437dd0
        // 40348e222a82878f,3ff66cc98ee50885,bffac52ef6190468 403eb8a12d7e4cc6,3fffcdd741d91216,bff70aba548a8c0a
        // 404470327e545c8c,3ff66a8fba545b96,bff74d015f384e8f 404edcbcbab4aad6,3fe8e822785fe911,c000897503bd10b7
        // bfe213ff0da0e2fe,bff5b6eb6aeeddae,3fa246bda825d152 40348c6d7c6a9f23,3ff3809846682e2a,bff5f52e821e6d81
        // 403ebaa4d00a748a,3ffb083e12dec1da,bff36817ca44216c 404467f96093c3d9,3ff34c2555e0efb2,bff1d8034d67f9a4
        // 404ee553cb248bd9,3fe2614ca61ecaac,bffb83579a5e24a6 bfdf009d26f8db9f,bff845c210ed81cd,3fd4e588134cf21c
        // 40348ab8ce52b62f,3ff09466fdeb5369,bff1252e0e23d6b5 403ebca87296a05a,3ff642a4e3e473c0,bfef8aea7ffb71d0
        // 40445fc042d328f6,3ff02dbaf16d826d,bfe8c60a772f4afd 404eedeadb946cde,3fd7b4eda7bb588a,bff5f3c52d4227e4
        // bfd9d93c32aff142,bffad498b6ec25ea,3fe3c11c38ca9507 40348904203acda6,3feb506b6adcf0e7,bfe8aa5b34527f8d
        // 403ebeac1522cc60,3ff17d0bb4ea25c2,bfe845a56b6ea1ca 4044578725128e24,3fea1ea119f42974,bfdbb81ca71d45b9
        // 404ef681ec044de4,3fc54e8406723777,bff06432c0262b21 bfd4b1db3e670700,bffd636f5ceaca08,3fed0f7467eeb106
        // 4034874f7222e67a,3fe57808d9e33af9,bfde14b498baa1cb 403ec0afb7aef4c4,3fe96ee50bdfabcc,bfe1006056e1cf92
        // 40444f4e0751f5a8,3fe3e1cc510d4f24,bfb790917f6fcbc3 404eff18fc742ee8,bfa3334d0a490888,bfe5a940a6145cb5 R1
        // Geom2d_TrimmedCurve 0000000000000000 4010000000000000 0000000000000000,0000000000000000
        // 0000000000000000,3ff0000000000000 0000000000000000,4000000000000000 0000000000000000,4008000000000000
        // 0000000000000000,4010000000000000 R2 Geom2d_TrimmedCurve 0000000000000000 4010000000000000
        // 40009724e2ec0000,0000000000000000 40009724e2ec0000,3ff0000000000000 40009724e2ec0000,4000000000000000
        // 40009724e2ec0000,4008000000000000 40009724e2ec0000,4010000000000000 ER 0000000000000000 0000000000000000 -- CASE
        // sweep-evolved 8 IN bfdc4a20ec000000,bff99e728429efb4,3fdeb188f0c3b7d8 2 0 4 SWEEP 1 3f1983dd22621105 0 0 0 0 SURF
        // Geom_BSplineSurface 0000000000000000 40009724e2ec0000 0000000000000000 4010000000000000 BS 1 10 2 241 2 30 0 0 0 0
        // UK 0000000000000000x2 40009724e2ec0000x2 VK 0000000000000000x11 3fe8fcabceb2a471x8 3febab2343737660x8
        // 3fed21abec7f2260x8 3fee6992a0af6a85x8 3feec65827ce83a2x8 3fef953db7bd55f3x8 3ff0000000000000x10 3ff0cfe79e790398x8
        // 3ff19fcf3cf20730x8 3ff33f9e79e40e5fx8 3ff67f3cf3c81cbex8 3ffce5a35a2e8324x8 4000000000000000x10 4001a604e04a74c5x8
        // 40023db3ae93673bx8 40030699dc1fd859x8 400421c712c96f49x8 4008000000000000x10 4008818f6fb87060x8 4008b5fba966a806x8
        // 4008cff9e8619390x8 4008dddc5a1ba8b0x8 4008ee19443773b2x8 400900bfa26b21a4x8 4009249ff8fb8847x8 400943d053a2cc25x8
        // 400a19a48a96c935x8 400aab19f479389cx8 4010000000000000x11 PR 122012e8983faeee
        // bfe4a7af87c55820,bff32814c4f03994,bfd053d8a9437dd4 404eff18fc742ee9,bfa3334d0a490918,bfe5a940a6145cb7 GRID
        // bfe4a7af87c55820,bff32814c4f03994,bfd053d8a9437dd4 40348e222a82852e,3ff66cc98ee5066f,bffac52ef6190178
        // 403eb8a12d7e467c,3fffcdd741d90c81,bff70aba548a87fb 404470327e545cb0,3ff66a8fba545b4b,bff74d015f384dd4
        // 404edcbcbab4aad5,3fe8e822785fe91c,c000897503bd10b7 bfe213ff0da0e2f4,bff5b6eb6aeeddb1,3fa246bda825d11c
        // 40348c6d7c6a9cc8,3ff3809846682bf8,bff5f52e821e6b07 403ebaa4d00a7131,3ffb083e12debe50,bff36817ca441f9b
        // 404467f96093c2bc,3ff34c2555e0ee6b,bff1d8034d67f995 404ee553cb248bda,3fe2614ca61ecab1,bffb83579a5e24a9
        // bfdf009d26f8db90,bff845c210ed81ce,3fd4e588134cf21b 40348ab8ce52b462,3ff09466fdeb5181,bff1252e0e23d496
        // 403ebca872969be6,3ff642a4e3e4701e,bfef8aea7ffb6e78 40445fc042d328c8,3ff02dbaf16d818b,bfe8c60a772f4aaa
        // 404eedeadb946cdf,3fd7b4eda7bb588a,bff5f3c52d4227e5 bfd9d93c32aff138,bffad498b6ec25ec,3fe3c11c38ca950a
        // 40348904203acbfc,3feb506b6adcee14,bfe8aa5b34527c4b 403ebeac1522c69a,3ff17d0bb4ea21ed,bfe845a56b6e9db9
        // 4044578725128ed3,3fea1ea119f42956,bfdbb81ca71d4456 404ef681ec044de4,3fc54e8406723768,bff06432c0262b20
        // bfd4b1db3e6706e0,bffd636f5ceaca09,3fed0f7467eeb105 4034874f7222e396,3fe57808d9e33926,bfde14b498ba9ed2
        // 403ec0afb7aef14f,3fe96ee50bdfa778,bfe1006056e1ccfa 40444f4e0751f4df,3fe3e1cc510d4f97,bfb790917f6fcd61
        // 404eff18fc742ee9,bfa3334d0a490918,bfe5a940a6145cb7 R1 Geom2d_TrimmedCurve 0000000000000000 4010000000000000
        // 0000000000000000,0000000000000000 0000000000000000,3ff0000000000000 0000000000000000,4000000000000000
        // 0000000000000000,4008000000000000 0000000000000000,4010000000000000 R2 Geom2d_TrimmedCurve 0000000000000000
        // 4010000000000000 40009724e2ec0000,0000000000000000 40009724e2ec0000,3ff0000000000000
        // 40009724e2ec0000,4000000000000000 40009724e2ec0000,4008000000000000 40009724e2ec0000,4010000000000000 ER
        // 0000000000000000 0000000000000000
        ["944E7C2B92512805"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): sweep-evolved 8:",
    };

    public static IEnumerable<object[]> KindNames() => SweepRecordingCases.Kinds.Select(k => new object[] { k.Name });

    // Decision 1776: native's second derivatives of GuideTrihedronAC are wrong (OCCT #1681). With them right, a pipe
    // along a guide is a different approximation: the sweep's error, the first line to differ, comes out smaller.
    private static bool IsGuideTrihedronFixed(string theKind, string theNative, string thePort)
    {
        if (theKind != "pipe-guide")
        {
            return false;
        }

        string[] aNLines = theNative.Split('\n'), aPLines = thePort.Split('\n');
        int i = 0;
        while (i < aNLines.Length && i < aPLines.Length && aNLines[i] == aPLines[i])
        {
            ++i;
        }

        string[] aN = aNLines[i].Split(' '), aP = aPLines[i].Split(' ');
        return aN[0] == "PIPE" && aP[0] == "PIPE" && aN[1] == aP[1]
               && BitConverter.Int64BitsToDouble(Convert.ToInt64(aP[3], 16)) < BitConverter.Int64BitsToDouble(Convert.ToInt64(aN[3], 16));
    }

    // Decision 1815: native's second derivatives of the quasi-angular conversion and of GetCircle are wrong. Where they're
    // printed, only those lines differ (differences of first derivatives hold the right answer, GeomFill_SweepTests); a
    // pipe along an edge approximates with them, so comes out a different B-spline, its error within the same tolerance.
    private static bool IsSecondDerivativeFixed(string theKind, string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        if (theKind is "package" or "blendfunc")
        {
            return aN.Length == aP.Length && Enumerable.Range(0, aN.Length).All(i => aN[i] == aP[i] || (aN[i].Split(' ')[0] == aP[i].Split(' ')[0]
                                                                                                         && aN[i].Split(' ')[0] is "C2W" or "D2V" or "D2W"));
        }
        if (theKind != "pipe-edge")
        {
            return false;
        }

        int k = 0;
        while (k < aN.Length && k < aP.Length && aN[k] == aP[k])
        {
            ++k;
        }
        string[] aNWords = aN[k].Split(' '), aPWords = aP[k].Split(' ');
        return aNWords[0] == "PIPE" && aPWords[0] == "PIPE" && aNWords[1] == aPWords[1] && aNWords[2] == aPWords[2]
               && Number(aPWords[3]) < 1.0e-4 && IsThroughPoints(aN, aP, Number(aNWords[3]));
    }

    // Decision 83001: where native's fit ran out of its 30 spans and says its error is past the tolerance, 1e-4, the port's
    // is made again with more, is within it, and passes through native's points
    private static bool IsOutOfSpans(string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        int i = 0;
        while (i < aN.Length && i < aP.Length && aN[i] == aP[i])
        {
            ++i;
        }
        if (i == aN.Length || i == aP.Length)
        {
            return false;
        }

        string[] aNWords = aN[i].Split(' '), aPWords = aP[i].Split(' ');
        int anError = aNWords[0] switch { "PIPE" => 3, "SWEEP" => 2, _ => 0 };
        return anError > 0 && aNWords.Length == aPWords.Length
               && Enumerable.Range(0, aNWords.Length).All(k => k == anError || aNWords[k] == aPWords[k])
               && Error(aNWords) > 1.0e-4 && Error(aPWords) <= 1.0e-4 && Knots(aN).Length == 31 && Knots(aP).Length > 31
               && IsThroughPoints(aN, aP, Error(aNWords));

        double Error(string[] words) => Number(words[anError]);
    }

    private static double Number(string theHex) => BitConverter.Int64BitsToDouble(Convert.ToInt64(theHex, 16));

    private static string[] Words(string[] theLines, string theTag) =>
        theLines.FirstOrDefault(line => line.StartsWith(theTag + " ", StringComparison.Ordinal))?.Split(' ')[1..] ?? [];

    // The surface's knots along the path
    private static double[] Knots(string[] theLines) => [.. Words(theLines, "VK").Select(static knot => Number(knot.Split('x')[0]))];

    // Whether the port's surface passes through native's points (GRID: five along the path at each of five across it), as
    // near as the two fits' errors let it: 1e-4 each, or native's own error in its last span, which covers what its others
    // didn't reach
    private static bool IsThroughPoints(string[] theNative, string[] thePort, double theNativeError)
    {
        string[] aNPoints = Words(theNative, "GRID"), aPPoints = Words(thePort, "GRID");
        double[] aKnots = Knots(theNative);
        return aNPoints.Length == 25 && aPPoints.Length == 25 && Enumerable.Range(0, 25).All(k =>
        {
            double v = aKnots[0] + (aKnots[^1] - aKnots[0]) * (k % 5) / 4.0;
            double[] aNPoint = [.. aNPoints[k].Split(',').Select(Number)], aPPoint = [.. aPPoints[k].Split(',').Select(Number)];
            double anOff = Math.Sqrt(aNPoint.Zip(aPPoint, static (a, b) => (a - b) * (a - b)).Sum());
            return anOff <= 1.0e-4 + (v > aKnots[^2] && v < aKnots[^1] ? Math.Max(theNativeError, 1.0e-4) : 1.0e-4);
        });
    }

    [Theory]
    [MemberData(nameof(KindNames))]
    public void Port_matches_native_bit_for_bit(string theKind)
    {
        int aCount = SweepRecordingCases.Kinds.Single(k => k.Name == theKind).Count;
        ConcurrentBag<(int Seed, string Native, string Port)> aDiffs = [];
        int anIntended = 0;
        Parallel.For(0, aCount, aSeed =>
        {
            string aNative = SweepRecordingCases.Native[$"{theKind} {aSeed}"];
            string aPort = SweepRecordingCases.Run(theKind, aSeed);
            if (aNative == aPort)
            {
                return;
            }
            if (IsPipeBetweenTwoSections(theKind, aNative, aPort) || IsSectionMoved(theKind, aNative, aPort) || IsGuideTrihedronFixed(theKind, aNative, aPort) || IsSecondDerivativeFixed(theKind, aNative, aPort)
                || IsOutOfSpans(aNative, aPort))
            {
                Interlocked.Increment(ref anIntended);
            }
            else
            {
                aDiffs.Add((aSeed, aNative, aPort));
            }
        });
        output.WriteLine($"{theKind}: {aCount} cases, {anIntended} intended differences");
        foreach ((int aSeed, string aNative, string aPort) in aDiffs.OrderBy(d => d.Seed))
        {
            string[] aN = aNative.Split('\n'), aP = aPort.Split('\n');
            int i = 0;
            while (i < aN.Length && i < aP.Length && aN[i] == aP[i])
            {
                i++;
            }
            output.WriteLine($"{theKind} {aSeed}: first difference at line {i}");
            output.WriteLine("  native: " + (i < aN.Length ? Trim(aN[i]) : "<end>"));
            output.WriteLine("  port:   " + (i < aP.Length ? Trim(aP[i]) : "<end>"));
        }
        KnownDifferences.Check(output, aDiffs.OrderBy(d => d.Seed).Select(d => $"{theKind} {d.Seed}:\n{d.Native}\n--\n{d.Port}"), Known, k => k.Contains($": {theKind} ", StringComparison.Ordinal));
    }

    /// <summary>
    /// Plan 3.2's third level (occt-issues.md, unit 5L2's GeomFill_Pipe::Init row; Kerf unit 10K1, decision 1436): a
    /// pipe between two sections, which native gave up with GeomFill_ImpossibleContact on a path the corrected Frenet
    /// trihedron corrects, is built.
    /// </summary>
    private static bool IsPipeBetweenTwoSections(string theKind, string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        int i = 0;
        while (i < aN.Length && i < aP.Length && aN[i] == aP[i])
        {
            i++;
        }
        return theKind == "pipe-2sect" && i < aN.Length && i < aP.Length
               && aN[i].StartsWith("PIPE 0 3 ", StringComparison.Ordinal) && aP[i].StartsWith("PIPE 1 0 ", StringComparison.Ordinal);
    }

    /// <summary>
    /// Plan 3.2's third level (occt-issues.md, unit 5L2's GeomFill_SweepSectionGenerator::Perform row; Kerf unit 10K2,
    /// decision 1481): the generator's sections of types 1 to 3, which native left at the first one's place, are moved
    /// along the path: only the sections' poles and derivatives (SP and SDV lines) differ, as many of them.
    /// </summary>
    private static bool IsSectionMoved(string theKind, string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        return theKind == "secgen" && aN.Length == aP.Length
               && Enumerable.Range(0, aN.Length).All(i => aN[i] == aP[i] || (aN[i].Split(' ')[0] is "SP" or "SDV"
                                                                             && aN[i].Split(' ')[0] == aP[i].Split(' ')[0]
                                                                             && aN[i].Split(' ').Length == aP[i].Split(' ').Length));
    }

    private static string Trim(string theLine) => theLine.Length > 300 ? theLine[..300] + "..." : theLine;
}
