# Jitui Vanguard

An original [battle.training](https://battle.training) Armor bot (Season 3 "Combined Arms").

**Bot page:** https://battle.training/bots/jitui-vanguard

## What it does

`jitui-bot.js` is a self-written controller (not a copy of the house starter):

- Drafts 2× MBT + 2× scout (12 points) and pushes concentrated on the heavy centre
  objective while a scout grabs the near flank early.
- Navigation via Dijkstra distance fields per objective — terrain-speed aware and
  building-safe (passability read from `h.rules.terrainSpeed`, so city/bridge maps work).
- Contact memory with velocity tracking, focus fire on the weakest high-value target,
  and lead shots computed from shell speed.
- Range-band positioning, halt-to-shoot against move dispersion, no steering on the
  MBT's firing tick, friendly-fire lane checks, artillery-warning dodges.
- Score-aware late game (hold when ahead, hunt remembered contacts when behind),
  ammo resupply trips, stuck backoff, sticky missile lock and artillery cluster fire
  for support drafts.

## Local test results

Tested with the official SDK (`arena-sim.mjs` + `local-test.mjs`, rules s3):

```
node local-test.mjs jitui-bot.js --rules s3 --seeds 30 --vs brawler,holder,hunter,random
games 240  W-L-D 195-45-0  win rate 81.3%
  vs brawler 51-9 · vs holder 46-14 · vs hunter 43-17 · vs random 55-5
  refused orders 0.0/game · replays verified 240/240

--family city   (90 games): 80.0%   --family bridge (90 games): 71.1%
```

For comparison, the unmodified house starter scored 28.3% on the same harness
(10 seeds vs brawler/holder/hunter).

## Disclosure

This bot was built and entered as part of a paid promotion / bot bounty campaign
(promotedby.ai) for battle.training. The code and results above are genuine and
reproducible with the commands shown.
