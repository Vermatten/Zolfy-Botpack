# Zolfy bots (RLBot v5)

Three hard-coded RLBot v5 bots by Vermatten. None of them uses machine learning. They move by **chain dashing**: a series of flip-free dashes on the ground and on walls, planned by a search in a Rust planner.

| Bot | Agent ID | Role |
|---|---|---|
| Zolfy | `Vermatten/Zolfy/Normal` | Plays the ball: shots, aerials, rotation |
| St.Zolfy | `Vermatten/Zolfy/Goalie` | Goalkeeper: stays home, saves what comes |
| DemoDash-V3 | `Vermatten/Zolfy/Demo` | Chain-dashes into opponents to demolish them |

## Honest status

Zolfy is **worse than Necto**. It is not a strong bot, and it should not be treated as one. I started this method of making hard-coded bots chain dash, and the bots here are the first ones built with it.

## Running them

1. Build with [bob](https://github.com/RLBot/bob) (needs Docker running): `bob build bob.toml`, then `bob split bob_build`.
2. In the RLBot GUI, add the folder `bob_build_x86_64-windows` (Windows) or `bob_build_x86_64-linux` (Linux). That one folder adds all three bots.

Each bot needs a car with the Octane hitbox.

## Layout

- `bob.toml`: one `[[config]]` per bot. Each builds with `bot.Dockerfile` (or `prebuilt.Dockerfile` for DemoDash-V3).
- `Zolfy/`, `St.Zolfy/`, `DemoDash-V3/`: each bot's `rlbot/` folder. `bot.py` is the entry point, `bot.spec` the PyInstaller spec.
- `planners/dashstriker/`: Rust source for the planner used by Zolfy and St.Zolfy.
- `planners/demodash/`: Rust source for the planner used by DemoDash-V3 on Linux.
- `DemoDash-V3/rlbot/chaindash_planner.dll`: the Windows planner for DemoDash-V3, committed as built.

The planner library is built from source in Docker, except the DemoDash-V3 Windows DLL, which is committed as built.

## Credit

St.Zolfy's challenge timing comes from St. Peter, the goalkeeper of the Kamael family by Impossibum (RLBotPack). See `St.Zolfy/README.md`.

## Planner source and build instructions

The bots use a Rust planner that is compiled into a shared library. This file says where the source is and how to build it.

### Where the source is

| Bot | Planner source | Committed binary |
|---|---|---|
| Zolfy, St.Zolfy | `planners/dashstriker/` | `Zolfy/rlbot/chaindash_planner.dll`, `St.Zolfy/rlbot/chaindash_planner.dll` |
| DemoDash-V3 | `planners/demodash/` | `DemoDash-V3/rlbot/chaindash_planner.dll` |

The Linux libraries (`libchaindash_planner.so`) are built from the same source by `prebuilt.Dockerfile`, so you don't need to build them by hand.

Both crates are Rust edition 2024 and have a `Cargo.lock`. The `dashstriker` crate includes a patched copy of `rocketsim` in `planners/dashstriker/rocketsim`. The `demodash` crate uses `rocketsim` 0.4.3 from crates.io.

### Build a planner yourself

1. Install Rust with rustup (stable, a version that supports edition 2024).
2. From the planner folder, run:

   ```
   cargo build --release --locked
   ```

3. The library is in `target/release/`:
   - Windows: `chaindash_planner.dll`
   - Linux: `libchaindash_planner.so`

4. Copy it into the bot's `rlbot/` folder.

### How the committed binaries compare

Rebuilding from this source gives a file of the same size as the committed binary. The hashes differ because the compiled file contains build metadata (build IDs and timestamps), which changes on every build.

| Planner | Committed DLL (MD5, bytes) | Rebuilt from source (MD5, bytes) |
|---|---|---|
| `dashstriker` | `1AC63295AFAE8BDE8DCC17DE61A09376`, 837120 | `735B7BD8197A999D0D30FF60FFFB5586`, 837120 |
| `demodash` | `B4BFFFB547BBA4EF9119C956A3746887`, 803328 | `8458295738A02898ACA5BD5CF6FEA470`, 803328 |

The rebuilt files were built with rustc 1.99.1 on Windows, using the same `Cargo.lock` files.
