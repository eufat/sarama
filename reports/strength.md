# Printed part strength

Calculated, not physically tested. Values come from linear finite-element models of the parts in `cad/build.py` and from filament data sheets. Break-test your own prints before relying on them.

## Result

Safety factor (SF) is strength divided by peak stress. Below 1 the part is expected to fail at that load. Mass is the solid volume times filament density, an upper bound for the page 3 settings.

| Part | Mass each, g | Slow gait SF | Rapid gait SF | Overload SF | Servo stall SF | Fatigue SF, 1e6 cycles |
|---|---|---|---|---|---|---|
| 03/04 carrier, PETG | 22.8 | 1.81 | 0.77 | 1.37 | 2.73 | 0.38 |
| 01 keel, PETG | 97.1 | 5.41 | 2.28 | 2.61 | 5.21 | 1.13 |
| 05 thigh, PETG | 20.2 | 1.61 | 0.83 | 1.17 | 2.30 | 0.39 |
| 07 shin, PETG | 13.4 | 5.10 | 3.26 | 3.20 | 4.54 | 1.29 |
| 03/04 carrier, PETG-CF | 22.5 | 3.62 | 1.54 | 2.73 | 5.46 | 0.76 |
| 01 keel, PETG-CF | 95.6 | 6.90 | 2.91 | 3.33 | 6.66 | 1.45 |
| 05 thigh, PETG-CF | 19.9 | 2.66 | 1.32 | 1.88 | 3.76 | 0.63 |
| 07 shin, PETG-CF | 13.2 | 8.11 | 4.19 | 4.30 | 6.69 | 2.00 |

The design targets are slow gait 4, overload 3 and fatigue 1. **The leg parts miss them.** MG996R legs carry about three times the mass of the MG90S version on the same style of plate and horn.

- **Print 03, 04 and 05 in PETG-CF.** In plain PETG the rapid gaits (keys f and v) give 0.77 for the carrier and 0.83 for the thigh, so a break is expected. Do not run f or v on plain PETG legs.
- In PETG-CF all rapid gait factors are above 1, but the margin on the thigh is only 1.32.
- Fatigue stays below 1 for the carrier and thigh in both materials. Treat them as wear parts. Inspect them after each session and replace them at the first white line.

With PETG layer strength one standard deviation low (12.6 MPa), the slow gait SF is 1.20 for the carrier, 4.32 for the keel, 1.06 for the thigh and 3.38 for the shin.

Displacement of the loaded face for 10 N at the foot, one part flexible at a time: carrier 0.23 mm, keel 0.13 mm, thigh 1.88 mm, shin 1.03 mm.

## Shape

- **Carrier.** 3 mm flanges tie a 9 mm horn block to the ear plate. An open slot over the 5 mm seat takes horn holes from 8.8 to 17.2 mm. It prints pad down. The peak sits at the slot edge beside the hub opening, across the layers.
- **Keel.** Frames of 5 mm behind each servo window, floor gussets and tied board posts. It needs the wall count on page 3 of the manual.
- **Thigh.** Two 3 mm rails on the outer face, closed in to the screw slot around the hip horn. The cowl sits on them with 0.5 mm foam. The peak moves between the horn seat and the top corners of the knee servo window.
- **Shin.** A straight plate with a tapered spine that forks around the horn screws. Left and right are the same shape apart from the foot boss.

## Loads

- **Slow gait.** Largest foot forces in the simulator for walk, reverse, turns, leans, side steps, orbit and stand, four runs per mode plus two stressed walks. The peak is 32 N.
- **Rapid gait.** The same for fast trot and slalom. The peak is 62 N. It is one 2 ms simulator step with a rigid floor and foot, so a real tread should soften it. The simulator does not flex the leg.
- **Servo supply.** Both gait loads come from the 6 V servo model. The current 4.8 V model and policy peak lower, at 28 N and 57 N, so the table keeps the higher loads.
- **Overload.** 43 N on one foot in any direction, about three times the robot's weight. It is reduced where it would load a servo beyond twice stall, because the gears yield first.
- **Stall.** One MG996R at 11 kgf·cm (its 6 V figure) against a jammed foot.
- **Fatigue.** Nominal walk, with 15% of static strength allowed at 1e6 cycles. Published PETG tests stop below 2e5 cycles, so this is an extrapolation. The same 15% is applied to PETG-CF without data.

Horn joints are held only at the two arm screws' strip, so the hub screw's help is ignored. Stress within 1.5 mm of a held or loaded face is excluded, and the highest 0.02% of the volume is dropped to avoid mesh spikes. Bare results are for solid parts.

## Material data

Printed specimens, from the vendor sheets. XY is flat and Z is across the layers. n.p. means not published. Bambu specimens were annealed and dried, so expect less from normal prints.

| Property | PETG [1] (used above) | PETG, weaker brand [2] | PETG-CF [3] | PC [4] | PAHT-CF [5] |
|---|---|---|---|---|---|
| Tensile strength XY, MPa | 46.2 yield | 31.9 | 59 | 62 | 88 |
| Tensile strength Z, MPa | 19.0 ± 6.4 | 13.4 ± 2.0 | 38 ± 3 | 56 ± 2 | 64 ± 3 |
| Elastic modulus XY / Z, MPa | 1939 / 1711 | 1472 / 1087 | 2460 / 1340 | 2110 / 1450 | 3860 / 2180 |
| Flexural strength XY / Z, MPa | 78.9 / 50 | 53.7 / n.p. | 83 / 62 | 108 / 55 | 140 / 68 |
| Flexural modulus XY / Z, MPa | 1882 / 1489 | 1174 / n.p. | 2890 / 1680 | 2310 / 1620 | 4120 / 1680 |
| Charpy notched XY, kJ/m² | 7.9 | 5.1, notch not stated | 15.7 | 7.5 | 22.8 |
| Elongation at break XY / Z, % | 7.6 / 1.8 | 6.8 / 1.3 | 10.4 / 4.7 | 3.8 / 2.1 | 10.4 / 5.2 |
| HDT at 0.45 MPa, °C | 76 | 78 | 74 | 112 | 194 |
| Hardness | 76 Shore D | n.p. | n.p. | n.p. | n.p. |

Tests follow ISO 527, 178, 179 and 75 (Ultimaker tensile: ASTM D3039; hardness: ISO 7619-1). They are close to, but not interchangeable with, ASTM D638, D790, D256, D648 and D2240.

1. [Ultimaker PETG v1.00](https://um-support-files.ultimaker.com/materials/2.85mm/tds/PETG/Ultimaker-PETG-TDS-v1.00.pdf)
2. [PolyLite PETG V5.2](https://cdn.shopify.com/s/files/1/0789/2979/files/PolyLite_PETG_TDS_V5.2.pdf)
3. [Bambu PETG-CF V2.0](https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PETG-CF_Technical_Data_Sheet.pdf)
4. [Bambu PC V2.0](https://www.additive-x.com/shop/mpattachments/file/viewonline/id/591/product_id/2340)
5. [Bambu PAHT-CF V2.0](https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PAHT-CF_Technical_Data_Sheet.pdf)

## Limits

- Peak stress moves by up to about 10% with mesh size, and the thigh and carrier overload values by up to 25%. Treat smaller differences as noise.
- Screw joints are modelled as bonded. Preload, creep, slip, the nylon horn and the servo gears are not checked. The nylon horn may be the weakest link with this servo. Retighten the ear and horn screws after the first hour.
- Infill below 100% lowers these values.
- Sharp impacts, heat softening and moisture are not modelled.

## Bench check

1. Print one spare carrier and one thigh from the same spool and settings.
2. Bolt each to a horn on a fixed block, as on the robot. Hang a slowly filled container from the servo ears, across the thin direction.
3. Compare the breaking load between PETG and PETG-CF prints. A break along flat layer lines points to weak layer bonding. Dry the filament, raise the nozzle temperature and reduce fan speed.
4. Inspect the carrier corners and keel servo screws for white lines after each session.
