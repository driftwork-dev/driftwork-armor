# driftwork-armor

An original JavaScript Armor (Season 3 "Combined Arms", `s3.0.1`) tank commander bot for [battle.training](https://battle.training/).

- **Live bot page:** https://battle.training/bots/driftwork-armor
- **Ladder:** https://battle.training/ladder

## Strategy

1. **Squad Draft:** `3× MBT` (12-point budget) — 480 total HP, 20 frontal armor, 135 coordinated volley damage.
2. **Dijkstra Flow-Field Navigation:** Precomputed in `hello(h)` for every objective using `h.rules.terrainSpeed[class] > 0`, favoring roads (`1.6×`), avoiding impassable terrain (including Season 3 buildings, class `8`), and adding a soft clearance penalty near walls and bridge corners.
3. **Frontal Armor Angling:** Keeps the hull front (`armor: 20` vs `10` side / `4` rear) turned toward the nearest visible threat while the independent turret tracks the squad's focus target.
4. **Focus Fire & Ammo Guard:** Scores visible enemies by threat class and remaining HP, predicts target velocity using `shellSpeed`, checks 3D line-of-sight over `map.heights` and terrain blockers (ruins, buildings, dense forest) before spending ammo, and avoids friendly splash.
5. **Stabilized Firing & Artillery Dodge:** Cuts throttle briefly right before reload completes to eliminate `moveDispersion`, and sprints away from `o.incoming` artillery shells.
6. **Formation Separation & Anti-Deadlock:** Lateral separation keeps MBTs from blocking one another in streets and bridge approaches, paired with automatic reverse-and-turn recovery when `u.blocked` triggers.

## Local Benchmark (`local-test.mjs --rules s3 --profile`)

Reproduced with the official Season 3 engine (`s3.0.0`, nature/city/bridge mix):

| Opponent | W-L-D |
| --- | --- |
| `brawler` | 12–0–0 |
| `holder` | 12–0–0 |
| `hunter` | 12–0–0 |
| `random` | 12–0–0 |
| **Total** | **48–0–0 (100.0%)** |

- Refused orders per game: `0.0`
- Tick errors: `0` across all 48 games
- Replays verified: `48/48`
- Server smoke test (`s3.0.1`): `nature`, `city`, and `bridge` all passed with `failures: 0, timeouts: 0, exceptions: 0, budgetMaxPerTick: 1`.

## License

MIT
