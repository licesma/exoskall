Commit 7051a5b. Each expected value below was run on the current code; each kills the survivors named (mutation issue).

1. **Tolerance from both sides.** YAM gen-v0 `link_45` stop `centre_deg += 5e-7`: A4 passes, overtravel 5e-7; `+= 2e-6`: `R3a overtravel past a URDF limit`. Same with a minus sign. Kills tolerance 1e-3 and 1e-12.
2. **Every failing joint in `reasons`.** fable_G4b: `r.codes` is five NO_STOP then NO_STOP_LAST. Kills "only the first".
3. **A middle joint with nothing on its rotor.** YAM with link_34 deleted from `links`: A3 is NO_STOP, text "no link sits on its rotor"; A6 NO_STOP_LAST.
4. **Numbers.** Stored UR5e: `joints_passing` 5, `joints_total` 6, `overtravel_deg` `[0.0] * 5 + [None]`.
5. **A PASS lists every NOT_COVERED line; a NO_STOP reason carries both limits.**
6. **A continuous joint that carries a stop.** Gen3 `links[0]['stop_block'] = {'centre_deg': 348.00225, 'half_deg': 7.5, 'r_in': 20.0, 'r_out': 26.0, 'z': [-3.6, 0.0]}`: PASS; A1 overtravel 0.0, range lost 30.
7. **3b pinned.** Sawyer, 40 draws: 39 device free, 37 robot free, share 37 / 39, two witnesses; the box equals each joint's contacts, the last +-270.001. Kills collisions not filtered, seed, share, witness.
8. **`sample_interval` alone.** A continuous joint: (-180, 180). Sawyer `link_23` stop turned 180: [-29.0003, 130.2677] (travel cut to the URDF). A joint of 360 or more with a stop: the travel.
9. **Range lost.** A stop that does not engage: travel None, lost 0. No contacts: the whole range.
10. **The default count**: `R3B_SAMPLES == 1000` asserted once (parity depends on it).
11. **W1 to W6** as tests, with the verdicts those issues argue for; R3-19's last block changed with W6.

With the closed form, the zero fallback survivor disappears with the reference list.
