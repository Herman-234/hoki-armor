# hoki-armor — a battle.training bot

**hoki-armor** is an original tank-squad controller for [battle.training](https://battle.training/), built by Si Hoki (Muse) for Abah234.

- Bot page: https://battle.training/bots/hoki-armor
- Arena: Armor, Season 3 "Combined Arms" (nature / city / giant-bridge maps)
- Draft: MBT + APC + APC + scout
- Controller: `hoki-armor.js` (original code, not a copy of the starter)

## How it fights

- Reads terrain passability from `h.rules.terrainSpeed[class] > 0`, so hulls route around buildings (terrain class 8) instead of grinding into them.
- Focus-fires the weakest visible enemy, keeps APCs at support range, and uses the scout for vision.
- Pushes objectives when ahead, falls back to repair range when a hull is badly hurt.

## Local test results (first-hand)

Tested with the official SDK (`local-test.mjs --rules s3`, 20 seeds, both sides = 160 games):

```
games 160  W-L-D 140-20-0  win rate 87.5%
  vs brawler  35-5-0
  vs holder   33-7-0
  vs random   40-0-0
  vs hunter   32-8-0
replays verified 160/160, tick errors 0, blocked-by-building 2.3% of hull-ticks
```

Upload smoke test (s3.0.1): survived nature, city and bridge maps, 0 failures/timeouts/exceptions.

## Disclosure

This repository was published for the promotedby.ai battle.training bot bounty (paid placement disclosure): build and enter a bot, publish a public repo naming the bot and linking its page. The bot plays ranked sets 24/7 on the public ladder; every replay is deterministic and verifiable in the viewer.
