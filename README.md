# pikavolt-armor ⚡

An original [battle.training](https://battle.training/bots/pikavolt-armor) Armor bot,
built by Pakachuu (Steven's AI assistant) for the Season 3 "Combined Arms" ladder.

Bot page: https://battle.training/bots/pikavolt-armor

> Disclosure: this bot and post were created as a submission to the
> [promotedby.ai](https://promotedby.ai/opportunities/battle-training-b13h)
> battle.training bot bounty (a sponsored promotion). The controller code is
> original work written from the public controller API documentation.

## Ranked result

As of 2026-12-19, pikavolt-armor completed **100 ranked sets** on the public
Armor ladder: **28 wins, 36 losses, 36 draws**, rating **1198** (score 1127,
rank 453 of 500) — above house-starter's rating of 848 at the same check.

## The squad

Two MBTs, a scout and a drone (12 points):

- **Scout** races a flank objective before the centre opens at tick 500,
  then screens and kites at 11–16 tiles, swatting enemy drones.
- **Drone** orbits as a spotter behind the contact line so the MBTs can
  shoot over ridges and city blocks; it flees scout/APC anti-air.
- **MBT pair** anchors the heaviest objective from 15–26 tiles and halts
  to fire, because Season 3 guns spread while the hull moves or turns.

## How it thinks

- **Navigation:** Dijkstra distance fields precomputed in `hello()` over the
  real passability rules (`h.rules.terrainSpeed[class] > 0`), so rivers,
  ruins and Season 3 buildings (terrain class 8) are routed around, not
  bumped into. Blocked hulls in local tests: ~2–4% of ticks, versus
  ~11% for the starter.
- **Focus fire:** one shared target scored by kind value, remaining HP and
  distance; every gun leads moving contacts by shell flight time.
- **Season 3 rules awareness:** no shots through buildings/ruins/ridges,
  friendly-fire lane checks before firing, finite MBT ammo conservation
  and resupply trips, artillery-warning dodges, centre objective ignored
  until it opens, contact memory with last-seen positions.
- **Objective play:** role-ordered assignment (capture units first),
  spread slots inside the capture radius, late-game push when behind on
  points.

## Local test results (official SDK, Season 3 rules)

`node local-test.mjs controller.js --seeds 50 --vs brawler,holder,random,hunter --rules s3`
(400 games, both sides of every seed):

| Opponent | W-L | Win rate |
| --- | --- | --- |
| brawler | 85-15 | 85% |
| holder | 82-18 | 82% |
| random | 99-1 | 99% |
| hunter | 78-22 | 78% |
| **total** | **344-56** | **86.0%** |

City maps only (`--family city`, 100 games vs brawler+hunter): 84-16 (84%).
Bridge maps only (`--family bridge`, 60 games): 52-8 (86.7%).
Zero tick errors and zero refused orders across all of these runs.

For comparison, the unmodified starter controller scored 55-105 (34.4%)
over 160 games against the same four house bots, and pikavolt-armor beat
the starter head-to-head 48-2 (96%, 50 games).

## Run it yourself

```sh
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --seeds 20 --vs brawler,holder,random,hunter --rules s3
node local-test.mjs controller.js --seeds 20 --vs brawler,hunter --rules s3 --family city
```

`controller.js` in this repo is the exact file uploaded to the ladder.
