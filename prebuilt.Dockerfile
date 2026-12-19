# Rendered by bob once per [[config]] in bob.toml.
# bot_dir = the bot folder in this repo, planner_dir = the Rust planner it uses.
#
# DemoDash V3: the Windows planner is the exact DLL committed in the bot folder (it is what the bot was tested with).
# The Linux planner is built from planner_dir, which holds the source of that same DLL
# (checked: the rebuilt Windows code sections are byte-identical to the committed DLL).

# Stage 1: build the Linux planner library from source, and take the committed Windows DLL as it is.
FROM rust:1-slim AS planner
WORKDIR /planner
COPY {planner_dir}/ ./
RUN cargo build --release --locked
RUN mkdir /out && cp target/release/libchaindash_planner.so /out/
COPY {bot_dir}/rlbot/chaindash_planner.dll /out/

# Stage 2: bob's own PyInstaller steps (same as bob's pyinstaller builder), plus the planner.
FROM ghcr.io/virxec/bob-base-images/python-cross:v1

COPY {bot_dir}/rlbot /usr/src/botsrc
COPY --from=planner /out/ /usr/src/botsrc/
WORKDIR "/usr/src/botsrc"

RUN mkdir _BOB_OUT

# Windows: PyInstaller under Wine
RUN WINEDEBUG=-all WINEPATH="Z:\\usr\\src\\win\\git\\cmd" wine ../win/uv.exe pip install -p ../win/python pyinstaller --requirement requirements.txt
RUN WINEDEBUG=-all WINEPATH="Z:\\usr\\src\\win\\git\\cmd" wine ../win/python/python.exe -m PyInstaller bot.spec
RUN mv ./dist ./_BOB_OUT/x86_64-pc-windows-msvc

# Linux: PyInstaller natively
RUN UV_PYTHON="/usr/src/linux/python" ../linux/uv pip install pyinstaller --requirement requirements.txt
RUN ../linux/python/bin/python -m PyInstaller bot.spec
RUN mv ./dist ./_BOB_OUT/x86_64-unknown-linux-gnu

CMD ["/bin/bash", "-c", "cd _BOB_OUT && bsdtar -cf - *"]
