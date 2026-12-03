# Overnight run, 2 to 3 December 2026

**Simulation only.** / **시뮬레이션 결과**입니다. Details: [v2_direct walking](v2-direct-walking.md), [crouch](crouch-v1.md).

## Results

- **Best walk, [rom-walk-v2](../../policies/rom-walk-v2/README.md):** 0.126 m/s, measured strides of about 41 mm, ±1.0° roll in one demo run, 2.54 m in
  20 s in 10 of 10 trials, turns within 4°. The December 2 walk (`cadence`) was ±1.8° at 0.10 m/s with 37 mm strides.
- **Fast walk, [rom-walk-fast-v1](../../policies/rom-walk-fast-v1/README.md):** 0.158 m/s, measured strides of about 50 mm, ±1.2° roll, 10 of 10 for
  15 s. It overshoots a 90° turn by 7°.
- **Crouch, stand up and walk on:** one crouch policy plus a 1 s cross-fade between policies. 510 of 512 randomized robots finished with
  rom-walk-v2. Without the cross-fade, 68 of 128 did (measured with rom-walk-v1).
- **More push training for the crouch gave no gain** (front and back pushes still limited to 0.2 m/s when crouched).

## Found and fixed

- **The recent walks stand on a flat 36 × 49 mm contact box, not the curved paw underside.** `--paw-collision mesh` does nothing on `v2_direct` and
  `v2_direct_rom`. A curved-foot copy of the robot (`v2_direct_paw`) was trained and compared; it walks about as well, with ±1.5° roll at
  0.132 m/s and larger turn errors. The foot needs a decision.
- The 0.16 m/s straight tests first showed 0 of 10. The robots had walked into the back wall of the home scene at 2.76 m, not fallen.
- **Stride lengths first published here were wrong (corrected 3 December, afternoon).** They were computed as speed × gait cycle, not measured.
  Contact recordings show about four footfalls per cycle instead of two, plus a left knee that bends backwards by up to 30° in the demo
  routes. A retrained walk that fixes both is in progress on a separate branch.
- `stride_b` push results were first reported with `stride_a`'s numbers; the table in the walking report has the right ones.

## Not done

- No policy has run on a real robot. Backward and sideways walking, and getting up, were not started.
- `v2_direct_paw` is on the local branch `experiment/v2-direct-paw`, which is not pushed. Its trained policies are only on the training PC.
