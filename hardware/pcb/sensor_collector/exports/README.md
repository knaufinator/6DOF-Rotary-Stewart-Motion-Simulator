# Collector board: recovered design files

[Hook-up guide](../README.md) · [Hardware](../../../README.md)

These are the original files for the "Sensor array for 6dof" REV 1.0 collector board, recovered unchanged from commit `64332d7` ("sensor array update - layer change for text", 15 March 2021) of the original 6DOF-Rotary-Stewart-Motion-Simulator repository. The schematic sheet is dated 5 September 2020; the Gerbers were last exported from EasyEDA v6.4.17 on 15 March 2021. The four recovered files below are byte-identical to that commit.

| File | Original path in the commit | SHA-256 |
| --- | --- | --- |
| [Schematic_Sensor_array.png](Schematic_Sensor_array.png) | `Controller Schematic/Schematic_Sensor array.png` | `e587fa878325587c5472dc8b02c5a5d16ab2f0bf7b2d7425392b475917d31bc2` |
| [PCB_Sensor_Array.png](PCB_Sensor_Array.png) | `images/PCB_Sensor_Array.png` | `6533b2fe793c61d9acbcbe16c08d49137968725a04152d52872329f1e556af81` |
| [BOM_Sensor_array.csv](BOM_Sensor_array.csv) | `Controller Schematic/BOM_Sensor array.csv` | `38cf4aeb52ed5690d7e31c7e90fa1d1bf004779e057e07ed49eae1e937b87584` |
| [Sensor_Array_Gerber_PCB.zip](Sensor_Array_Gerber_PCB.zip) | `Controller PCB Gerber/Sensor_Array_Gerber_PCB.zip` | `d318ba49e7ce1a36d57fa17f4fe0e6c60fe7be9a07b22a1cabaae842593faff2` |

[gerber/](gerber/) is the same ZIP unpacked for reading in place: top and bottom copper, both silkscreens, both solder masks, the board outline and the plated and non-plated drill files. Upload the ZIP, not the loose files, when ordering.

Limits of this set:

- **No editable source.** The commit holds only image exports and Gerbers. The EasyEDA schematic and PCB source files were not in the repository, and there is no PDF export.
- **The BOM is tab-separated UTF-16**, as EasyEDA wrote it. It lists the RJ45 (`SS-6488S-A-NF`) and six generic 3-pole PCB screw terminals with no manufacturer part.
- **Spaces in the two `Controller Schematic` file names were replaced with underscores** here. The contents are unchanged.
- **Fabrication was not re-verified.** These files have not been re-run through a current design-rule check or compared against a built board.

The pin mapping in the [hook-up guide](../README.md) was traced twice from this set: once from the schematic image and once from the copper in `gerber/Gerber_TopLayer.GTL` and `gerber/Gerber_BottomLayer.GBL`, using the contact numbers `1` and `8` printed on the bottom silkscreen to identify the RJ45 pads. Both give the same result.
