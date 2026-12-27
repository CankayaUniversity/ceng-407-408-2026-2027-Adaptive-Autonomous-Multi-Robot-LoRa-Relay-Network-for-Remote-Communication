# Simulation

`index.html` is the simulator. Open it with a double click. It was tested in a Chromium browser, so use Chrome or Edge for a presentation. It is one file and needs no internet connection or installation.

It runs the C code of [`../algorithms`](../algorithms), compiled to WebAssembly: real encrypted frames, beacons, retries and the state machine of every vehicle. Three copies of the fleet run at the same time in the same place, one per RV2 strategy.

Turkish presentation notes: [`SUNUM.md`](SUNUM.md). Model, sources and limits: [`MODEL.md`](MODEL.md).

## Controls

| Action | How |
| --- | --- |
| Rotate, move, zoom | Drag, Shift + drag (or right button), wheel |
| Move a vehicle | Drag it |
| Stop, power off, battery, go to | Click a vehicle |
| Pause / views / hide panels | Space / 1 2 3 / H |
| Park a truck beside RV2 | T |
| Obstacles | Choose a tool, click the map; R rotates, Esc ends |
| Guided demo | "Start the demo", then arrow keys or a presenter remote |

`index.html?lang=en` opens the English version.

## Results

200 maps per site, one simulated hour each, 100 messages per hour. The maps (seeds 2001–2200) were not used while the algorithms were developed. Delivered messages in %, mean ± 95 % confidence interval of the mean:

| Site | Truck after 10 min | Fixed | Documented | Adaptive | RV2 drove, documented / adaptive |
| --- | --- | --- | --- | --- | --- |
| City | yes | 88.6 ± 2.5 | 84.4 ± 3.0 | 94.5 ± 1.4 | 120 m / 53 m |
| City | no | 99.7 ± 0.1 | 94.8 ± 1.7 | 99.2 ± 0.6 | 77 m / 10 m |
| Forest | yes | 48.3 ± 5.0 | 85.0 ± 2.7 | 90.9 ± 2.0 | 93 m / 51 m |
| Forest | no | 99.8 ± 0.1 | 98.6 ± 0.9 | 99.7 ± 0.1 | 38 m / 6 m |
| Open field | yes | 78.1 ± 4.1 | 94.5 ± 1.3 | 96.4 ± 1.1 | 73 m / 35 m |
| Open field | no | 99.8 ± 0.1 | 99.8 ± 0.1 | 99.8 ± 0.1 | 23 m / 4 m |

- **Moving helps when something blocks the path.** The gain over a fixed relay is largest in the forest.
- **Moving gains nothing when the path is clear.** The adaptive strategy then stays close to the fixed relay. The documented one loses messages because it searches after every short fade.
- **Stopping matters.** The documented strategy pauses one minute after a search and starts again without limit. The adaptive one parks after three searches, tells the operator and tries again after 30 minutes, or earlier if the surroundings change.
- The adaptive means with the truck are above the 90 % of NFR-01, but not every single run is.
- The largest airtime of any vehicle was 9.67 %, below the 10 % limit.

Hours until the full battery of RV2 is empty, with the truck, mean of 24 maps (seeds 2001–2024):

| Site | Fixed | Documented | Adaptive |
| --- | --- | --- | --- |
| City | 68 | 50 | 66 |
| Forest | 68 | 61 | 66 |
| Open field | 68 | 63 | 67 |
| City, motors drawing 3 times as much | 68 | 38 | 63 |

EV1 and EV3 last about 45 hours. In this experiment they are recharged so that it ends with RV2.

These numbers depend on the assumptions in `MODEL.md`. They compare strategies; they do not predict the range of the real vehicles.

## Experiments

```bash
make -C simulation cli
```

```bash
./simulation/build/lora_sim --map forest --weather storm --seeds 200 --first-seed 2001
```

Options: `--map city|forest|field`, `--weather clear|hot|rain|storm|snow|fog`, `--hours`, `--no-truck`, `--csv`, `--documented-dedup`, `--endurance` (run until the battery of RV2 is empty), `--motor-w W`, `--set KEY=VALUE` (any key of `lrn_config.c`). `tools/summarize.py` turns the CSV files into the numbers above.

After a change in the C code, `make -C simulation web` rebuilds `index.html`. This needs clang, wasm-ld and Node.js.

`lora_relay_sim.py` is the earlier Python simulation. It stays because section 9.2 of the final report refers to it.
