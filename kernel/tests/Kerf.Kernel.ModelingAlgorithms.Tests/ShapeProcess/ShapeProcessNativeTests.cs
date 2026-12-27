// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Exchange.Brep;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Extend;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;
using System.Collections.Concurrent;
using System.Globalization;
using System.IO.Compression;
using System.Reflection;
using System.Text;
using Kerf.Kernel.ModelingData.Tests;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// ShapeProcess against native OCCT's recordings (tools/shprocrec, unit 7C): OCCT's default sequences (IGES's and
/// STEP's, compiled into the port), the heal group's (data1, ToV4, remove1v, merge1v) and each operator alone, on
/// data/occ's shapes and the heal group's public inputs up to 60 kB. The port reads each input frozen, as a caller's,
/// and writes the recorder's records: Perform's result, the hash of the result's BRep text with the Free and Checked
/// columns masked (decision 347), the numbers of faces, edges and vertices, the history map (its size, and what each
/// of the input's root, solids, shells and faces became), the messages attached to the shapes (sorted texts) and what
/// the context's messenger printed. Every input is checked unchanged.
/// </summary>
public class ShapeProcessNativeTests(ITestOutputHelper output)
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 2994), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        // AIX.brep: native 'OP:SetTolerance 1 2748d8840a99a4d7 6 27 26 0 9e8df08afb3eb522 0 cbf29ce484222325 cbf29ce484222325'
        // port 'OP:SetTolerance 1 745f3a82daada1d2 6 27 26 0 9e8df08afb3eb522 0 cbf29ce484222325 cbf29ce484222325'
        ["7ABC41DF6FAC5206"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): AIX.brep:",
        // BUC60035-bspl-361.rle: native 'OP:SetTolerance 1 7ba73be37eb729a3 1 22 22 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 5e6c87ee1704aa91 1 22 22 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["6BF2FADE3E293486"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-bspl-361.rle:",
        // BUC60035-revol-105-cut.rle: native 'ToV4 1 224ae080fd69a9f5 1 9 9 1 09058207b59eeacd 2 aaaa3e1e121d65da
        // cbf29ce484222325' port 'ToV4 1 d0c72946858a58b8 1 9 9 1 09058207b59eeacd 2 aaaa3e1e121d65da cbf29ce484222325'
        ["00640B1AC2BDDB23"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-105-cut.rle:",
        // BUC60035-revol-105-cut.rle: native 'OP:SetTolerance 1 802f24cb77f172de 1 9 9 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 11e5b12307cd1b42 1 9 9 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["80AD69B35F7370C9"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-105-cut.rle:",
        // BUC60035-revol-105-cut.rle: native 'OP:BSplineRestriction 1 ef8b7cba5cd19012 1 9 9 1 09058207b59eeacd 1
        // d0b6ac94a1ec2b16 cbf29ce484222325' port 'OP:BSplineRestriction 1 5d09af0bbe421daa 1 9 9 1 09058207b59eeacd 0
        // cbf29ce484222325 cbf29ce484222325'
        ["235906E74159E15D"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-105-cut.rle:",
        // BUC60035-revol-143.rle: native 'ToV4 1 f2c2bfb096a57b8c 1 25 25 1 09058207b59eeacd 2 aaaa3e1e121d65da
        // cbf29ce484222325' port 'ToV4 1 38c7b70467106b82 1 25 25 1 09058207b59eeacd 2 aaaa3e1e121d65da cbf29ce484222325'
        ["095DDA392978AAE7"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-143.rle:",
        // BUC60035-revol-143.rle: native 'OP:BSplineRestriction 1 cc18fa290700a332 1 25 25 1 09058207b59eeacd 1
        // d0b6ac94a1ec2b16 cbf29ce484222325' port 'OP:BSplineRestriction 1 550652413fb2e34e 1 25 25 1 09058207b59eeacd 0
        // cbf29ce484222325 cbf29ce484222325'
        ["DA20BA513E5A76EC"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-143.rle:",
        // BUC60035-revol-220.rle: native 'ToV4 1 6e2ef3f721a095c9 1 8 8 1 09058207b59eeacd 2 aaaa3e1e121d65da
        // cbf29ce484222325' port 'ToV4 1 ab3143dd65cee5fa 1 8 8 1 09058207b59eeacd 2 aaaa3e1e121d65da cbf29ce484222325'
        ["3B56A18166789E7F"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-220.rle:",
        // BUC60035-revol-220.rle: native 'OP:BSplineRestriction 1 15e7fc5d7ada90cb 1 9 9 1 09058207b59eeacd 1 d0b6ac94a1ec2b16
        // cbf29ce484222325' port 'OP:BSplineRestriction 1 ff9d3f01280bf1c3 1 9 9 1 09058207b59eeacd 0 cbf29ce484222325
        // cbf29ce484222325'
        ["5844C6CBDC0790F3"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-revol-220.rle:",
        // BUC60035-ruled-2388.rle: native 'OP:SetTolerance 1 315299d7543b47e3 1 27 27 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 52ceb9d26e941e1d 1 27 27 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["FD2B88643302B2CC"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-ruled-2388.rle:",
        // BUC60035-ruled-351.rle: native 'OP:SetTolerance 1 15970a74ad163642 1 26 26 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 388526b54d4dbf60 1 26 26 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["AB8F225DE3ABF5A2"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60035-ruled-351.rle:",
        // BUC60277.rle: native 'ToV4 1 b464d7b7cada3125 2 7 4 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325' port
        // 'ToV4 1 6d8307ae8d1a2d59 2 7 4 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325'
        ["832D9438A77A0CAD"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUC60277.rle:",
        // BUG-CAPAR.brep: native 'ToV4 1 8ae3ef9d5122c4de 1 5 5 1 09058207b59eeacd 1 d0b6ac94a1ec2b16 cbf29ce484222325' port
        // 'ToV4 1 d3093de4616d2fce 1 5 5 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        ["DB56CC89701B8027"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUG-CAPAR.brep:",
        // BUG-CAPAR.brep: native 'OP:SetTolerance 1 133b3cb65f736d64 1 5 5 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 d04be2554a551580 1 5 5 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["636DC51415D260C4"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUG-CAPAR.brep:",
        // BUG-CAPAR.brep: native 'OP:BSplineRestriction 1 8d9b2081681482d1 1 5 5 1 09058207b59eeacd 1 d0b6ac94a1ec2b16
        // cbf29ce484222325' port 'OP:BSplineRestriction 1 f52d49a16dfe44d8 1 5 5 1 09058207b59eeacd 0 cbf29ce484222325
        // cbf29ce484222325'
        ["C3A0255C826C20AD"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): BUG-CAPAR.brep:",
        // CCH_conge1.rle: native 'OP:SetTolerance 1 6557dad21b1a6e85 9 26 13 0 1f6f128004982cde 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 947da4eedef06002 9 26 13 0 1f6f128004982cde 0 cbf29ce484222325
        // cbf29ce484222325'
        ["BCB8291C6650EF23"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CCH_conge1.rle:",
        // CFI_g1234fio.rle: native 'OP:SetTolerance 1 0241ae3ed30cb776 7 12 8 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 a451af6a9df17c5e 7 12 8 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325'
        ["4DF93555832DB4DF"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CFI_g1234fio.rle:",
        // CFI_g5678fip.rle: native 'OP:SetTolerance 1 f8a155fc0cd74266 7 12 8 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 dfbca170f6bfa65a 7 12 8 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325'
        ["7D2138D3FADA1461"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CFI_g5678fip.rle:",
        // CIN001_a49.rle: native 'ToV4 1 e6b47bc850a6eaa7 1 11 11 1 09058207b59eeacd 4 663d72723bce2759 cbf29ce484222325' port
        // 'ToV4 1 df5d63e10220b896 1 11 11 1 09058207b59eeacd 3 6b7d9d0fd1758334 cbf29ce484222325'
        ["BFFB3C0A9318E36B"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CIN001_a49.rle:",
        // CIN001_b51.rle: native 'OP:SetTolerance 1 fcef0bf911ed9899 1 4 4 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 0ceeecd1181bd05e 1 4 4 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["1292BE36AB25C3A8"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CIN001_b51.rle:",
        // CTO900_buc60219a.rle: native 'OP:SetTolerance 1 a5fb886b5073b68a 19 51 34 0 2cbe26de9134110b 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 e068865622d8440d 19 51 34 0 2cbe26de9134110b 0 cbf29ce484222325
        // cbf29ce484222325'
        ["2463B9CEC1323AE7"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO900_buc60219a.rle:",
        // CTO900_fra60656-part.rle: native 'OP:SetTolerance 1 7de2fa309099f8fd 10 24 16 0 d3f330c406206d0c 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 4eebb065a23c0e88 10 24 16 0 d3f330c406206d0c 0 cbf29ce484222325
        // cbf29ce484222325'
        ["F3965EDBF4D54E81"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO900_fra60656-part.rle:",
        // CTO900_ger60039a.rle: native 'OP:SetTolerance 1 52bc45cf1b1f7c8e 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 0f0d8a0635bb29e7 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325'
        ["CFF21F68008E2776"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO900_ger60039a.rle:",
        // CTO900_ger60041a.rle: native 'OP:SetTolerance 1 454108ba0b9b69ad 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 b144b4d9ae40b984 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325'
        ["A19B857C4619A23E"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO900_ger60041a.rle:",
        // CTO900_pro12953-part.rle: native 'OP:SetTolerance 1 a1f8c96a44e722a8 6 13 8 0 3d6d868841b4fff0 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 976bd46caf1ae674 6 13 8 0 3d6d868841b4fff0 0 cbf29ce484222325
        // cbf29ce484222325'
        ["194E5A5FF9946C97"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO900_pro12953-part.rle:",
        // CTO901_cts20138_outil.rle: native 'OP:SetTolerance 1 1db22f299d3d6288 14 28 16 0 969833fb4132fc35 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 830b5faa5b2215c8 14 28 16 0 969833fb4132fc35 0 cbf29ce484222325
        // cbf29ce484222325'
        ["3E82F6E0C3A44796"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO901_cts20138_outil.rle:",
        // CTO907_topo002-o1.brep: native 'OP:SetTolerance 1 0c1a791b4a51faa2 7 27 19 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 c6376271aca825b4 7 27 19 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325'
        ["CF8FEF5B4E0F838E"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO907_topo002-o1.brep:",
        // CTO907_topo002-o2.brep: native 'OP:SetTolerance 1 099ab7cfa4850c66 6 27 20 0 3d6d868841b4fff0 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 e6d1bc299fb4251b 6 27 20 0 3d6d868841b4fff0 0 cbf29ce484222325
        // cbf29ce484222325'
        ["82C0F8A0672C7364"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO907_topo002-o2.brep:",
        // CTO907_topo002.brep: native 'OP:SetTolerance 1 66c845e869975bb3 13 54 39 0 969833fb4132fc35 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 07d04012fde6493c 13 54 39 0 969833fb4132fc35 0 cbf29ce484222325
        // cbf29ce484222325'
        ["238BF101BA8EC16F"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO907_topo002.brep:",
        // CTO908_topo105-b.brep: native 'OP:SetTolerance 1 5efcda7f49b2eb46 9 43 35 0 01e96287ce9460e9 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 f6041df33a62a9d8 9 43 35 0 01e96287ce9460e9 0 cbf29ce484222325
        // cbf29ce484222325'
        ["15A6C104B8A5ADFC"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO908_topo105-b.brep:",
        // CTO908_topo105-e1.brep: native 'OP:SetTolerance 1 5ddf72d424ee5906 9 52 44 0 01e96287ce9460e9 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 08336a2113662735 9 52 44 0 01e96287ce9460e9 0 cbf29ce484222325
        // cbf29ce484222325'
        ["A82CE7774E7DE279"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO908_topo105-e1.brep:",
        // CTO908_topo105-e2.brep: native 'OP:SetTolerance 1 e8df365576bf5a31 9 37 29 0 01e96287ce9460e9 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 b07cd258d1a1b0ec 9 37 29 0 01e96287ce9460e9 0 cbf29ce484222325
        // cbf29ce484222325'
        ["DB71826294559251"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO908_topo105-e2.brep:",
        // CTO908_topo106-n.brep: native 'OP:SetTolerance 1 a349625eb3fe96ad 3 14 12 0 6b56f1a48339d17b 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 b81877fa594ed399 3 14 12 0 6b56f1a48339d17b 0 cbf29ce484222325
        // cbf29ce484222325'
        ["2EF9EE235C7E0348"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO908_topo106-n.brep:",
        // CTO909_IR2_TuyoPipe20.brep: native 'ToV4 1 3cfa296d90e1c920 4 6 4 4 fd474ba930136191 4 655ddef787e63364
        // cbf29ce484222325' port 'ToV4 1 231ccc1d88ec9759 4 6 4 4 fd474ba930136191 4 655ddef787e63364 cbf29ce484222325'
        ["B13E3FDF4996B7C6"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTO909_IR2_TuyoPipe20.brep:",
        // CTS22022-2.rle: native 'OP:SetTolerance 1 06bfc76858de22e5 4 6 4 0 9e8df08afb3eb522 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 7989653aa4fc6071 4 6 4 0 9e8df08afb3eb522 0 cbf29ce484222325
        // cbf29ce484222325'
        ["CF61A44E2AEF1FED"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): CTS22022-2.rle:",
        // SIL.brep: native 'OP:SetTolerance 1 ecc42fd9072c6e94 6 24 24 0 9e8df08afb3eb522 0 cbf29ce484222325 cbf29ce484222325'
        // port 'OP:SetTolerance 1 1c006d02731daf09 6 24 24 0 9e8df08afb3eb522 0 cbf29ce484222325 cbf29ce484222325'
        ["FE54A8AD24D617FA"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): SIL.brep:",
        // arx.rle: native 'ToV4 1 4e37f1abf1cc6113 5 15 11 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325' port 'ToV4
        // 1 d253997fd399c071 5 15 11 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325'
        ["BBF132D3DE62F8D4"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): arx.rle:",
        // arx.rle: native 'OP:SetTolerance 1 7294f99c8b747fa8 1 4 4 0 07d01707b497e58f 0 cbf29ce484222325 cbf29ce484222325'
        // port 'OP:SetTolerance 1 d620733a9e730e75 1 4 4 0 07d01707b497e58f 0 cbf29ce484222325 cbf29ce484222325'
        ["C2960C09CB1CACB4"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): arx.rle:",
        // arx.rle: native 'OP:BSplineRestriction 1 92b6cae0cad26614 1 4 4 1 09058207b59eeacd 1 d0b6ac94a1ec2b16
        // cbf29ce484222325' port 'OP:BSplineRestriction 1 9aad7efebae29e14 1 4 4 1 09058207b59eeacd 0 cbf29ce484222325
        // cbf29ce484222325'
        ["60A55735940DECFF"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): arx.rle:",
        // cts17785-part.rle: native 'OP:SetTolerance 1 dbac56e763f4fb10 3 5 3 0 6b56f1a48339d17b 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 9404bbe3d5dada44 3 5 3 0 6b56f1a48339d17b 0 cbf29ce484222325
        // cbf29ce484222325'
        ["CB500E9BFBED4367"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): cts17785-part.rle:",
        // cts20960b.rle: native 'OP:SetTolerance 1 440c4c80ce575be9 7 14 9 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 877efdb59312ab09 7 14 9 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325'
        ["ADDF3001283D532D"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): cts20960b.rle:",
        // cts40185_ailette.rle: native 'OP:SetTolerance 1 b1ecf7a700e6c475 10 20 12 0 d3f330c406206d0c 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 a76fd948c602da79 10 20 12 0 d3f330c406206d0c 0 cbf29ce484222325
        // cbf29ce484222325'
        ["AA700FDEA057C0E3"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): cts40185_ailette.rle:",
        // err_f_2.rle: native 'OP:SetTolerance 1 9a4a64be6cc11627 1 12 12 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 c90f233a0b106b8d 1 12 12 0 07d01707b497e58f 0 cbf29ce484222325
        // cbf29ce484222325'
        ["F805DDC126BF5572"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): err_f_2.rle:",
        // ger60039a.brep: native 'OP:SetTolerance 1 7ec72b6389491a21 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 7e9ec30b40972288 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325'
        ["401F29DB269AD89A"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): ger60039a.brep:",
        // ger60041a.rle: native 'OP:SetTolerance 1 ee6aaca4cdfda192 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 dfba55d12c69dfff 11 24 15 0 46a8fe1669196f13 0 cbf29ce484222325
        // cbf29ce484222325'
        ["870BAD4D23545C92"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): ger60041a.rle:",
        // heal-Face1.rle: native 'ToV4 1 822e59bfe169a0dc 2 6 2 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325' port
        // 'ToV4 1 1376f40f5c55f4eb 2 6 2 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325'
        ["A7A7C67CAAB9C512"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): heal-Face1.rle:",
        // ma-test2.rle: native 'ToV4 1 04cac4f6ca556598 2 6 2 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325' port
        // 'ToV4 1 38a61297efca0a59 2 6 2 1 08d93d07b5793aa3 1 14f03c5f9693ec13 cbf29ce484222325'
        ["88A7846961BE2BA5"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): ma-test2.rle:",
        // pro12903a.rle: native 'OP:SetTolerance 1 b03a487f94ddbf04 1 6 6 0 29339f8e6836abd1 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 e203e80cef9b0cc1 1 6 6 0 29339f8e6836abd1 0 cbf29ce484222325
        // cbf29ce484222325'
        ["5C29B4ADEE0108D0"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): pro12903a.rle:",
        // pro14621_b.rle: native 'OP:SetTolerance 1 3a11a87f80eddb39 7 15 10 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 c2d26c27a7ad3486 7 15 10 0 161b7687a68ec487 0 cbf29ce484222325
        // cbf29ce484222325'
        ["8FA521554E655B62"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): pro14621_b.rle:",
        // pro15042.rle: native 'OP:SetTolerance 1 f714b2bc2dfeb4b4 10 32 24 0 d3f330c406206d0c 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:SetTolerance 1 cd5db50929ae4c16 10 32 24 0 d3f330c406206d0c 0 cbf29ce484222325
        // cbf29ce484222325'
        ["31D7AEA940F99181"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): pro15042.rle:",
        // sphereETR.rle: native 'ToV4 1 dc602c52770556d8 2 6 2 3 985b5b2468e78999 2 7f63ad0fcf747b0a cbf29ce484222325' port
        // 'ToV4 1 e366b5dd9939ac41 2 6 2 3 985b5b2468e78999 2 7f63ad0fcf747b0a cbf29ce484222325'
        ["93F81952BE441F24"] = "decision 2793, an approximation past its tolerance gives way to the exact form (7eb774e08): sphereETR.rle:",
        // CTO900_pro6050a.rle: native 'OP:BSplineRestriction 1 85ed0b30ba22e49f 8 18 12 11 4fc722efb26a19b0 0 cbf29ce484222325
        // cbf29ce484222325' port 'OP:BSplineRestriction 1 0d5e12bea5b63836 8 18 12 11 4fc722efb26a19b0 0 cbf29ce484222325
        // cbf29ce484222325': no tolerance differs. An edge with two curves on a cylinder whose one face uses it once keeps, in
        // native's result, BRepTools_Modifier's placeholder (the line along U at V = 0) as its second curve there, 499 from the
        // edge under a tolerance of 1e-7; Kerf stores the one curve, and the text is native's but for that curve and the numbers
        // of those after it
        ["4DCE375C80D164DE"] = "lane KMU's modifier without its placeholder curve (fix/understated-made-tolerances): CTO900_pro6050a.rle:",
        // A whole torus's four seam uses share one vertex, so OCCT orders them by their vertices as they stand, jumps and all.
        // res4.rle: OCCT's healing leaves it invalid, its volume 39,899.48; Kerf's leaves it valid and as read, 39,886.33.
        // torus.rle and torusETR.rle are the same shapes either way, their seams listed from another place
        // res4.rle: native 'FromIGES 1 59773677ed15871e 3 7 5 5 00f3cce232c9b143 1 73cfb6bad85cce40 cbf29ce484222325'
        // port 'FromIGES 1 98d193b8e55f996f 3 8 5 5 00f3cce232c9b143 0 cbf29ce484222325 cbf29ce484222325'
        ["F9DD01F45AB9BF29"] = "decision 86901, a torus's seams put in order by their curves: res4.rle:",
        // res4.rle: native 'FromSTEP 1 59773677ed15871e 3 7 5 5 00f3cce232c9b143 1 73cfb6bad85cce40 cbf29ce484222325'
        // port 'FromSTEP 1 98d193b8e55f996f 3 8 5 5 00f3cce232c9b143 0 cbf29ce484222325 cbf29ce484222325'
        ["14EA86E693A78D39"] = "decision 86901, a torus's seams put in order by their curves: res4.rle:",
        // res4.rle: native 'OP:FixShape 1 59773677ed15871e 3 7 5 5 00f3cce232c9b143 1 73cfb6bad85cce40 cbf29ce484222325'
        // port 'OP:FixShape 1 98d193b8e55f996f 3 8 5 5 00f3cce232c9b143 0 cbf29ce484222325 cbf29ce484222325'
        ["7A6B3401442EACD3"] = "decision 86901, a torus's seams put in order by their curves: res4.rle:",
        // torus.rle: native 'FromIGES 1 530a6c78db460d5c 1 2 1 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        // port 'FromIGES 1 ad12f7a7689c86f6 1 2 1 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        ["4E64CA4058375BBC"] = "decision 86901, a torus's seams put in order by their curves: torus.rle:",
        // torus.rle: native 'FromSTEP 1 530a6c78db460d5c 1 2 1 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        // port 'FromSTEP 1 ad12f7a7689c86f6 1 2 1 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        ["839798402B107320"] = "decision 86901, a torus's seams put in order by their curves: torus.rle:",
        // torus.rle: native 'OP:FixShape 1 530a6c78db460d5c 1 2 1 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        // port 'OP:FixShape 1 ad12f7a7689c86f6 1 2 1 1 09058207b59eeacd 0 cbf29ce484222325 cbf29ce484222325'
        ["B07B5E80CAAED737"] = "decision 86901, a torus's seams put in order by their curves: torus.rle:",
        // torusETR.rle: native 'FromIGES 1 44ac8f919cb2109b 1 2 1 3 985b8e2468e7e042 0 cbf29ce484222325 cbf29ce484222325'
        // port 'FromIGES 1 07ff560e262f5999 1 2 1 3 985b8e2468e7e042 0 cbf29ce484222325 cbf29ce484222325'
        ["68BB1A3FFCABE588"] = "decision 86901, a torus's seams put in order by their curves: torusETR.rle:",
        // torusETR.rle: native 'FromSTEP 1 44ac8f919cb2109b 1 2 1 3 985b8e2468e7e042 0 cbf29ce484222325 cbf29ce484222325'
        // port 'FromSTEP 1 07ff560e262f5999 1 2 1 3 985b8e2468e7e042 0 cbf29ce484222325 cbf29ce484222325'
        ["51C59161420CAD74"] = "decision 86901, a torus's seams put in order by their curves: torusETR.rle:",
        // torusETR.rle: native 'OP:FixShape 1 44ac8f919cb2109b 1 2 1 3 985b8e2468e7e042 0 cbf29ce484222325 cbf29ce484222325'
        // port 'OP:FixShape 1 07ff560e262f5999 1 2 1 3 985b8e2468e7e042 0 cbf29ce484222325 cbf29ce484222325'
        ["28539C5660989623"] = "decision 86901, a torus's seams put in order by their curves: torusETR.rle:",
    };

    private static string Metadata(string theKey) =>
        typeof(ShapeProcessNativeTests).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>().Single(a => a.Key == theKey).Value.InThisCheckout()!;

    private static List<(string Name, List<string> Lines)> Sections()
    {
        using Stream aRes = typeof(ShapeProcessNativeTests).Assembly.GetManifestResourceStream("ShapeProcess.shprocrec.txt.gz")
                            ?? throw new InvalidOperationException("ShapeProcess.shprocrec.txt.gz");
        using GZipStream aGz = new(aRes, CompressionMode.Decompress);
        using StreamReader aReader = new(aGz, Encoding.Latin1);
        var aSections = new List<(string, List<string>)>();
        string? aLine;
        while ((aLine = aReader.ReadLine()) is not null)
        {
            if (aLine.StartsWith("FILE ", StringComparison.Ordinal))
            {
                aSections.Add((aLine[5..], []));
            }
            else
            {
                aSections[^1].Item2.Add(aLine);
            }
        }
        return aSections;
    }

    private static ulong Fnv(string theText)
    {
        ulong aHash = 14695981039346656037UL;
        foreach (char c in theText)
        {
            aHash ^= (byte)c;
            aHash *= 1099511628211UL;
        }
        return aHash;
    }

    private static string Text(in Shape theShape)
    {
        var aS = new StringWriter(CultureInfo.InvariantCulture) { NewLine = "\n" };
        BrepTools.Write(theShape, aS, true, false, FormatVersion.FormatVersion_VERSION_3);
        return aS.ToString();
    }

    private static int Count(in Shape theShape, ShapeKind theType)
    {
        if (theShape.IsDefault)
        {
            return 0;
        }
        var aMap = new IndexedSet<Shape>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        global::Kerf.Engine.Topology.Exploration.MapShapes(theShape, theType, aMap);
        return aMap.Count;
    }

    private static char TypeChar(in Shape theShape) => theShape.IsDefault ? 'n' : theShape.Type switch
    {
        ShapeKind.Compound => 'C',
        ShapeKind.CompositeSolid => 'c',
        ShapeKind.Solid => 'S',
        ShapeKind.Shell => 's',
        ShapeKind.Face => 'F',
        ShapeKind.Wire => 'W',
        ShapeKind.Edge => 'E',
        ShapeKind.Vertex => 'V',
        _ => '?',
    };

    /// <summary>A printer keeping what the messenger prints (every gravity), as the recorder's.</summary>
    internal sealed class StringPrinter : Printer
    {
        public readonly StringBuilder Text = new();

        public StringPrinter() => _traceLevel = Gravity.Trace;

        protected override void SendCore(string theString, Gravity theGravity)
        {
            Text.Append(theString).Append('\n');
        }
    }

    private static string Record(string theRun, in Shape theInput, global::Kerf.Engine.Healing.Process.ShapeContext theContext, bool theDone,
                                 StringPrinter thePrinter)
    {
        Shape aRes = theContext.Result();
        if (!aRes.IsDefault && !aRes.TShape()!.IsFrozen)
        {
            throw new InvalidOperationException($"{theRun}: the result isn't frozen");
        }
        string aBRep = Text(aRes);
        ulong aHash = ShapeUpgradeNativeTests.Hash(aBRep);
        if (s_dump is not null && s_name.Value is not null)
        {
            File.WriteAllText(Path.Combine(s_dump, $"{s_name.Value}.{(theRun.StartsWith("OP:", StringComparison.Ordinal) ? theRun[3..] : theRun)}.brep"), aBRep);
        }

        Dictionary<Shape, Shape> aMap = theContext.Map();
        var aSig = new StringBuilder();
        void Sign(in Shape theKey)
        {
            Shape aKey = theKey.Located(new Placement());
            aSig.Append(aMap.TryGetValue(aKey, out Shape aValue) ? TypeChar(aValue) : '-');
        }
        Sign(theInput);
        foreach (ShapeKind aType in new[] { ShapeKind.Solid, ShapeKind.Shell, ShapeKind.Face })
        {
            var aKeys = new IndexedSet<Shape>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
            global::Kerf.Engine.Topology.Exploration.MapShapes(theInput, aType, aKeys);
            for (int i = 0; i < aKeys.Count; i++)
            {
                Sign(aKeys[i]);
            }
        }

        var aTexts = new List<string>();
        if (theContext.Messages() is MsgRegistrator aMessages)
        {
            foreach (KeyValuePair<Shape, NCollection_List<Msg>> anItem in aMessages.MapShape())
            {
                for (var aMsg = new NCollection_List<Msg>.Iterator(anItem.Value); aMsg.More(); aMsg.Next())
                {
                    aTexts.Add(aMsg.Value().Value());
                }
            }
        }
        // std::sort of std::string: byte order
        aTexts.Sort(StringComparer.Ordinal);
        var aJoined = new StringBuilder();
        foreach (string aText in aTexts)
        {
            aJoined.Append(aText).Append('\n');
        }

        return string.Create(CultureInfo.InvariantCulture,
                             $"{theRun} {(theDone ? 1 : 0)} {aHash:x16} {Count(aRes, ShapeKind.Face)} {Count(aRes, ShapeKind.Edge)} {Count(aRes, ShapeKind.Vertex)} "
                             + $"{aMap.Count} {Fnv(aSig.ToString()):x16} {aTexts.Count} {Fnv(aJoined.ToString()):x16} {Fnv(thePrinter.Text.ToString()):x16}");
    }

    // KERF_SHPROC_DUMP: a directory the results' texts are written to, as the recorder's SHPROCREC_DUMP
    private static readonly string? s_dump = Environment.GetEnvironmentVariable("KERF_SHPROC_DUMP");

    private static readonly AsyncLocal<string?> s_name = new();

    private static string Run(string theRun, Func<string> theBody)
    {
        try
        {
            return theBody();
        }
        catch (Exception e) when ((Refusal.IsFailure(e) || e is NullReferenceException) && e is not ImmutableObjectException)
        {
            // an access violation natively (decision 977)
            return $"{theRun} THROW {(e is NullReferenceException ? "OSD_Exception_ACCESS_VIOLATION" : global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType()))}";
        }
    }

    private static string HealData => Path.Combine(Metadata("OcctSourceDir"), "tests", "heal", "data");

    private static string Sequence(in Shape theShape, string theRsc, string theSeq)
    {
        Shape aShape = theShape;
        // DRAWEXE's CSF_<name>Defaults: the heal group's files in its data directory, res in the dataset's brep directory;
        // IGES and STEP: OCCT's defaults, compiled into the port
        string? aDir = theRsc switch
        {
            "data" or "MDTV" => HealData,
            "res" => Path.Combine(Metadata("OcctTestDataDir"), "brep"),
            _ => null,
        };
        return Run(theSeq, () =>
        {
            var aPrinter = new StringPrinter();
            var aContext = new global::Kerf.Engine.Healing.Process.ShapeContext(aShape, theRsc, "", aDir);
            aContext.SetMessenger(new Messenger(aPrinter));
            bool isDone = global::Kerf.Engine.Healing.Process.ShapeProcess.Perform(aContext, theSeq);
            return Record(theSeq, aShape, aContext, isDone, aPrinter);
        });
    }

    private static string Operation(in Shape theShape, global::Kerf.Engine.Healing.Process.ShapeProcess.Operation theOperation)
    {
        Shape aShape = theShape;
        string aRun = "OP:" + s_operations[(int)theOperation];
        return Run(aRun, () =>
        {
            var aPrinter = new StringPrinter();
            var aContext = new global::Kerf.Engine.Healing.Process.ShapeContext(aShape, "");
            aContext.SetMessenger(new Messenger(aPrinter));
            bool isDone = global::Kerf.Engine.Healing.Process.ShapeProcess.Perform(aContext, new global::Kerf.Engine.Healing.Process.ShapeProcess.OperationsFlags(theOperation));
            return Record(aRun, aShape, aContext, isDone, aPrinter);
        });
    }

    private static readonly string[] s_operations =
    [
        "DirectFaces", "SameParameter", "SetTolerance", "SplitAngle", "BSplineRestriction", "ElementaryToRevolution",
        "SweptToElementary", "SurfaceToBSpline", "ToBezier", "SplitContinuity", "SplitClosedFaces", "FixWireGaps",
        "FixFaceSize", "DropSmallSolids", "DropSmallEdges", "FixShape", "SplitClosedEdges", "SplitCommonVertex",
    ];

    /// <summary>
    /// The recorder's runs on a frozen shape, in its order: made side by side, each from the shape as given, as one input's
    /// runs take minutes (decision 71002).
    /// </summary>
    internal static List<string> Runs(in Shape theShape)
    {
        Shape aShape = theShape;
        var aRuns = new List<Func<string>>
        {
            () => Sequence(aShape, "data", "data1"),
            () => Sequence(aShape, "MDTV", "ToV4"),
            () => Sequence(aShape, "res", "remove1v"),
            () => Sequence(aShape, "res", "merge1v"),
            () => Sequence(aShape, "IGES", "ToIGES"),
            () => Sequence(aShape, "IGES", "FromIGES"),
            () => Sequence(aShape, "STEP", "ToSTEP"),
            () => Sequence(aShape, "STEP", "FromSTEP"),
        };
        for (global::Kerf.Engine.Healing.Process.ShapeProcess.Operation anOperation = global::Kerf.Engine.Healing.Process.ShapeProcess.Operation.First; anOperation <= global::Kerf.Engine.Healing.Process.ShapeProcess.Operation.Last; anOperation++)
        {
            global::Kerf.Engine.Healing.Process.ShapeProcess.Operation aRun = anOperation;
            aRuns.Add(() => Operation(aShape, aRun));
        }
        var aRecords = new string[aRuns.Count];
        Parallel.For(0, aRecords.Length, i => aRecords[i] = aRuns[i]());
        return [.. aRecords];
    }

    // The records natively different, attributed (input and run). test.brep merge1v: ShapeFix_FixSmallSolid's Merge
    // builds the merged shell from OCCT's map of new free faces in hash order (TShape addresses), the port's in a
    // deterministic order (occt-issues.md, ShapeFix): the same faces, in another order.
    private static readonly HashSet<string> s_attributed = new(StringComparer.Ordinal)
    {
        "test.brep merge1v",
    };

    // Plan 3.2's third level (occt-issues.md, unit 7A's ShapeCustom_SweptToElementary rows; Kerf unit 10K1, decision
    // 1437): the operator, which failed natively with an access violation in NewCurve2d (status 0), succeeds (status
    // 1) on these heal inputs.
    private static readonly HashSet<string> s_sweptToElementaryNowSucceeds = new(StringComparer.Ordinal)
    {
        "DSE3.rle", "DSEwithTol1.rle", "cts20960b.rle",
    };

    private static bool SweptToElementarySucceeds(string theName, string theNative, string thePort) =>
        s_sweptToElementaryNowSucceeds.Contains(theName) && theNative.StartsWith("OP:SweptToElementary 0 ", StringComparison.Ordinal)
        && thePort.StartsWith("OP:SweptToElementary 1 ", StringComparison.Ordinal);

    // OP:SetTolerance runs BRepLib::UpdateTolerances in place, whose last step sets the tolerances it computed for each
    // (sub-shape, location) by iterating a map keyed by shape in hash order (TShape addresses): a TShape the input holds
    // at two locations (an instance), whose tolerances differ at each, ends with the last one OCCT iterates; the port
    // iterates in insertion order (occt-issues.md, unit 7C). Attributed only for inputs holding such a TShape.
    private static bool HoldsInstances(in Shape theShape)
    {
        var aSubShapes = new IndexedSet<Shape>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        global::Kerf.Engine.Topology.Exploration.MapShapes(theShape, aSubShapes);
        var aTShapes = new HashSet<global::Kerf.Engine.Topology.TShape>(ReferenceEqualityComparer.Instance);
        for (int i = 0; i < aSubShapes.Count; i++)
        {
            if (!aTShapes.Add(aSubShapes[i].TShape()!))
            {
                return true;
            }
        }
        return false;
    }

    // The records equal but for the result's hash
    private static bool SameButHash(string theNative, string thePort)
    {
        string[] aN = theNative.Split(' '), aP = thePort.Split(' ');
        return aN.Length == aP.Length && Enumerable.Range(0, aN.Length).All(j => j == 2 || aN[j] == aP[j]);
    }

    [Fact]
    public void Sequences_and_operators_AsNativeOCCT()
    {
        // The engine's routines called as native OCCT's are, from no public operation: the test is their boundary, and
        // watches for a fit kept past its tolerance, which native keeps without a word (decisions 2797, 2990)
        using InexactFits.Scope fits = InexactFits.Watch();
        global::Kerf.Engine.Healing.Process.OperLibrary.Init();
        var aByName = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach (string aFile in Directory.GetFiles(Path.Combine(Metadata("OcctSourceDir"), "data", "occ"), "*.brep"))
        {
            aByName[Path.GetFileName(aFile)] = aFile;
        }
        string aData = Metadata("OcctTestDataDir");
        Assert.True(!string.IsNullOrEmpty(aData) && Directory.Exists(aData), "OCCT's test data (tools/get-occt-testdata.ps1)");
        foreach (string aFile in Directory.EnumerateFiles(aData, "*", SearchOption.AllDirectories))
        {
            aByName.TryAdd(Path.GetFileName(aFile), aFile);
        }

        List<(string Name, List<string> Lines)> aSections = Sections();
        string? aOnly = Environment.GetEnvironmentVariable("KERF_SHPROC_ONLY");
        var aPorted = new ConcurrentDictionary<int, List<string>>();
        var aInstances = new ConcurrentDictionary<int, bool>();
        var aRestated = new ConcurrentDictionary<int, int>();
        int aMissing = 0;
        Parallel.For(0, aSections.Count, i =>
        {
            if (aOnly is not null && aSections[i].Name != aOnly)
            {
                return;
            }
            if (!aByName.TryGetValue(aSections[i].Name, out string? aPath))
            {
                Interlocked.Increment(ref aMissing);
                return;
            }
            Assert.True(BrepTools.Read(out Shape aShape, aPath), aPath);
            aShape.TShape()!.FreezeGraph(); // a caller's shape
            ShapeSnapshot aSnap = ShapeSnapshot.Of(aShape);
            if (HoldsInstances(aShape))
            {
                aInstances.TryAdd(i, true);
            }
            s_name.Value = aSections[i].Name;
            List<string> aRecords = Runs(aShape);
            aSnap.AssertUnchanged(aShape);
            if (!aRecords.SequenceEqual(aSections[i].Lines, StringComparer.Ordinal))
            {
                // Decision 3627: the healing states the curves it keeps by their measure on every knot span, which moves
                // tolerances (and what later steps make of them) from native's; an input whose records differ is run again
                // with the SameParameter stated as OCCT states it, and those records are the ones compared
                using IDisposable aNativeStatement = global::Kerf.Engine.Healing.Fixes.NativeSameParameterStatement.Scope();
                List<string> aNativeStated = Runs(aShape);
                aRestated.TryAdd(i, aNativeStated.Zip(aRecords).Count(p => p.First != p.Second));
                aRecords = aNativeStated;
            }
            aPorted[i] = aRecords;
        });

        int aFiles = 0, aRecordsCount = 0, anAttributed = 0, anIntended = 0;
        var aDifferences = new List<string>();
        for (int i = 0; i < aSections.Count; i++)
        {
            if (!aPorted.TryGetValue(i, out List<string>? aPort))
            {
                continue;
            }
            aFiles++;
            List<string> aNative = aSections[i].Lines;
            Assert.Equal(aNative.Count, aPort.Count);
            for (int k = 0; k < aNative.Count; k++)
            {
                aRecordsCount++;
                if (aNative[k] == aPort[k])
                {
                    continue;
                }
                string aRun = aNative[k].Split(' ')[0];
                if (s_attributed.Contains($"{aSections[i].Name} {aRun}")
                    || (aRun == "OP:SetTolerance" && aInstances.ContainsKey(i) && SameButHash(aNative[k], aPort[k])))
                {
                    anAttributed++;
                    continue;
                }
                if (SweptToElementarySucceeds(aSections[i].Name, aNative[k], aPort[k]))
                {
                    anIntended++;
                    continue;
                }
                aDifferences.Add($"{aSections[i].Name}:\n    native '{aNative[k]}'\n    port   '{aPort[k]}'");
            }
        }
        output.WriteLine($"{aFiles} inputs ({aMissing} not found), {aRecordsCount} records: "
                         + $"{aRecordsCount - aDifferences.Count - anAttributed - anIntended} identical, {anAttributed} attributed, "
                         + $"{anIntended} intended differences, {aDifferences.Count} different; "
                         + $"{aRestated.Values.Sum()} records in {aRestated.Count} inputs moved by the honest statement, compared as OCCT states it");
        foreach (string aD in aDifferences.Take(300))
        {
            output.WriteLine("  " + aD);
        }
        KnownDifferences.Check(output, aDifferences, Known);
        if (aOnly is null)
        {
            Assert.True(aFiles > 500);
        }
    }
}
