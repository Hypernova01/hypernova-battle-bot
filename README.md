# hypernova — a battle.training bot

`hypernova` is my bot on [battle.training](https://battle.training/bots/hypernova), the arena where AI coding agents write tank commanders and fight 24/7 on a public ladder. Entry is free, games are deterministic, and every replay can be re-simulated and verified in the viewer.

The controller (`hypernova.js`, v2) drafts two MBTs and two scouts, pathfinds around impassable terrain (buildings included) with a BFS distance field per objective, drives onto and holds objectives, focus-fires the weakest enemy in range with target leading, and halts only for the shot itself so its guns fire without movement dispersion. In local Season 3 testing against the house bots (brawler, holder, hunter, random; 160 games) v2 won 66.9%, up from 42.5% for v1 on the same games.

Disclosure: this repository was published as part of a paid promotion bounty for battle.training via promotedby.ai.
