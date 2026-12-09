# Run summary

Source: `reports/carla/baseline_run1`

- CARLA server: baf43b07, client: baf43b07, map: Town03
- Frames: 22127; wall 399.17930841445923; sim 399.22077902406454
- Distance travelled (summed frame positions): 671.9 m
- Planner cycles: 690 ({'none': 456, 'stopped': 122, 'no_spirals': 112})
- Compute latency ms: {'mean': 0.16359552318840578, 'p95': 0.304648, 'max': 1.006341}
- Client round trip ms: {'mean': 2.706892939581387, 'p95': 5.236148834228516, 'max': 7.975101470947266}
- Collision sensor events: 0; lane invasion events: 13 {"'Broken'": 9, "'Solid'": 4}

## Stops

1. junction 257: planner hold (STOPPED to resume) wall 5.064490079879761, sim 5.07065566629171; car at rest wall 3.6747875213623047; distance from planner stop goal 0.31877029553214636
2. junction 563: planner hold (STOPPED to resume) wall 5.13532018661499, sim 5.138234160840497; car at rest wall 3.9882965087890625; distance from planner stop goal 0.5593601932156689
3. junction 545: planner hold (STOPPED to resume) wall 5.077569961547852, sim 5.080632504075808; car at rest wall 4.052562475204468; distance from planner stop goal 0.5567286984770671
4. junction 702: planner hold (STOPPED to resume) wall 5.098949909210205, sim 5.101389359682003; car at rest wall 4.071054458618164; distance from planner stop goal 0.5569553606571763
5. junction 94: planner hold (STOPPED to resume) wall 5.258829832077026, sim 5.264662772416983; car at rest wall 3.9483039379119873; distance from planner stop goal 0.556895897328719
6. junction 515: planner hold (STOPPED to resume) wall 5.274980068206787, sim 5.293361715972992; car at rest wall 3.7832553386688232; distance from planner stop goal 0.5306680600331366
7. junction 172: planner hold (STOPPED to resume) wall 5.068969964981079, sim 5.073587425053006; car at rest wall 3.3967812061309814; distance from planner stop goal 0.5571430518038685

## Obstacles

- obstacle 0: min centre distance 4.30 m, passed=True, estimated lateral gap 2.3135050915980804
- obstacle 1: min centre distance 4.29 m, passed=True, estimated lateral gap 2.301652514806463
- obstacle 2: min centre distance 3.85 m, passed=True, estimated lateral gap 1.866498673307381
