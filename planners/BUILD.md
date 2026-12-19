# Planner source and build instructions

The bots use a Rust planner that is compiled into a shared library. This file says where the source is and how to build it.

## Where the source is

| Bot | Planner source | Committed binary |
|---|---|---|
| Zolfy, St.Zolfy | `planners/dashstriker/` | `Zolfy/rlbot/chaindash_planner.dll`, `St.Zolfy/rlbot/chaindash_planner.dll` |
| DemoDash-V3 | `planners/demodash/` | `DemoDash-V3/rlbot/chaindash_planner.dll` |

The Linux libraries (`libchaindash_planner.so`) are built from the same source by `prebuilt.Dockerfile`, so you don't need to build them by hand.

Both crates are Rust edition 2024 and have a `Cargo.lock`. The `dashstriker` crate includes a patched copy of `rocketsim` in `planners/dashstriker/rocketsim`. The `demodash` crate uses `rocketsim` 0.4.3 from crates.io.

## Build a planner yourself

1. Install Rust with rustup (stable, a version that supports edition 2024).
2. From the planner folder, run:

   ```
   cargo build --release --locked
   ```

3. The library is in `target/release/`:
   - Windows: `chaindash_planner.dll`
   - Linux: `libchaindash_planner.so`

4. Copy it into the bot's `rlbot/` folder.

## How the committed binaries compare

Rebuilding from this source gives a file of the same size as the committed binary. The hashes differ because the compiled file contains build metadata (build IDs and timestamps), which changes on every build.

| Planner | Committed DLL (MD5, bytes) | Rebuilt from source (MD5, bytes) |
|---|---|---|
| `dashstriker` | `1AC63295AFAE8BDE8DCC17DE61A09376`, 837120 | `735B7BD8197A999D0D30FF60FFFB5586`, 837120 |
| `demodash` | `B4BFFFB547BBA4EF9119C956A3746887`, 803328 | `8458295738A02898ACA5BD5CF6FEA470`, 803328 |

The rebuilt files were built with rustc 1.99.1 on Windows, using the same `Cargo.lock` files.
