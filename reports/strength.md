# Printed part strength

Calculated, not physically tested. Values come from linear finite-element models of the parts in `cad/build.py` and from filament data sheets. Break-test your own prints before relying on them.

## Result

Safety factor (SF) is strength divided by peak stress. Below 1 the part is expected to fail at that load. Each pair is before → after. The settings are those on page 3 of the manual. "Before" uses 4 walls, 4 skins and 40% infill.

| Part | Mass each, g | Gait SF | Overload SF | Servo stall SF | Fatigue SF, 1e6 cycles |
|---|---|---|---|---|---|
| 03/04 carrier, PETG | 4.58 → 4.59 | 1.26 → 2.56 | 1.69 → 3.30 | 2.34 → 4.35 | 0.21 → 0.43 |
| 01 keel, PETG | 51.5 → 49.6 | 2.26 → 3.46 | 1.98 → 2.99 | 6.16 → 9.64 | 0.41 → 0.62 |
| 05 thigh, PETG | 5.64 → 6.26 | 4.85 → 7.29 | 2.12 → 2.60 | 5.89 → 7.61 | 0.89 → 1.30 |
| 07 shin, PETG | 4.46 → 4.48 | 4.94 → 8.67 | 2.57 → 4.82 | 10.0 → 14.7 | 1.10 → 1.88 |
| 03/04 carrier, PETG-CF | 4.51 → 4.52 | 2.77 → 4.82 | 3.66 → 6.18 | 4.93 → 7.83 | 0.46 → 0.82 |
| 01 keel, PETG-CF | 50.7 → 48.9 | 2.62 → 4.21 | 2.29 → 3.66 | 8.79 → 14.1 | 0.47 → 0.76 |
| 05 thigh, PETG-CF | 5.55 → 6.16 | 5.93 → 9.37 | 2.54 → 3.02 | 7.16 → 8.86 | 1.09 → 1.50 |
| 07 shin, PETG-CF | 4.39 → 4.41 | 6.21 → 10.5 | 3.23 → 5.82 | 12.5 → 17.3 | 1.38 → 2.27 |

The design targets were gait 4, overload 3 and fatigue 1. In PETG the carrier misses gait and fatigue, the keel misses gait and fatigue, and the thigh misses overload. In PETG-CF only carrier and keel fatigue miss.

With PETG layer strength one standard deviation low (12.6 MPa), the new gait SF is 1.70 for the carrier, 2.29 for the keel, 4.83 for the thigh and 6.61 for the shin. The earlier carrier drops to 0.84.

Foot deflection under a 10 N side load, one part flexible at a time: carrier 3.77 → 2.35 mm, keel 3.03 → 2.74 mm, thigh 26.3 → 11.7 mm, shin 7.00 → 2.92 mm.

## What changed

- **Carrier.** End gussets, a 5.5 mm inner chamfer and a thicker pad with two screw pockets. The pockets accept horn holes at 5.6–7.3 and 13.7–15 mm, because purchased horns vary. A single open slot would cut the gait SF to 2.18. It prints pad down as before.
- **Keel.** A 3.2 mm frame behind each servo window, floor gussets and rail ramps. Stock came out of the floor, side walls and centre bulkhead. It needs 8 walls. At 4 walls and 40% its overload SF falls to about 2.3, and at 3 walls and 15% it is weaker than the earlier keel.
- **Thigh.** Two 2 mm rails on the outer face. The cowl sits on them with 0.5 mm foam. The tie slots moved from 7 to 4.2 mm off centre.
- **Shin.** A straight plate with a tapered spine that forks around the horn screws. Left and right are now the same shape.

Joint axes, 62 and 65 mm link lengths, horn and servo seats, screw positions and screw lengths are unchanged. The clearance grid (1,372 poses) and the 12-mode replay report no collisions. The smallest moving gap is 3.70 mm, previously 3.56 mm.

Total robot mass rises by about 0.7 g. With the part masses applied to the gait simulator over 11 modes, 13 seeds and two load cases, no run fell and joint angles differed by at most 1.5° RMS. Travel stayed within 3%, except weave under the stressed case, which lost 11%.

## Loads

- **Gait.** Largest foot forces recorded in the simulator over 13 modes and 14 runs per mode. The peak is 13 N.
- **Overload.** 15 N on one foot in any direction, about three times the robot's weight. It is reduced where it would load a servo beyond twice stall, because the gears yield first.
- **Stall.** One MG90S at 2.2 kgf·cm (its 6 V figure, higher than the 5 V rail gives) against a jammed foot.
- **Fatigue.** Nominal walk and fast gait, with 15% of static strength allowed at 1e6 cycles. Published PETG tests stop below 2e5 cycles, so this is an extrapolation. No test across the layers was found, and that direction governs the carrier and keel. The same 15% is applied to PETG-CF without data.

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

- Peak stress moves by about 5–10% with mesh size. Treat smaller differences as noise.
- Screw joints are modelled as bonded. Preload, creep, slip, the nylon horn and the servo gears are not checked. Retighten the ear and horn screws after the first hour.
- The model was checked against tensile and three-point bending formulas and agreed within about 1%.
- Sharp impacts, heat softening and moisture are not modelled.

## Bench check

1. Print one spare carrier and one thigh from the same spool and settings.
2. Bolt each to a horn on a fixed block, as on the robot. Hang a slowly filled container from the servo ears, across the thin direction.
3. Compare the breaking load with an earlier-shape print. A break along flat layer lines points to weak layer bonding. Dry the filament, raise the nozzle temperature and reduce fan speed.
4. Inspect the carrier corners and keel servo screws for white lines after each session.
