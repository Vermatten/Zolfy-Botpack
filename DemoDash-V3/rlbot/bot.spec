# PyInstaller spec, used by bob for Windows (under Wine) and for Linux.
import os
import sys

# The planner library is built by bot.Dockerfile next to this spec.
planner = "chaindash_planner.dll" if sys.platform == "win32" else "libchaindash_planner.so"

a = Analysis(
    ["bot.py"],
    pathex=["."],
    # The planner library is added next to this spec by prebuilt.Dockerfile; a missing file is left out.
    datas=[d for d in [
        (planner, "."),
        ("dashes.bin", "."),
        ("collision_meshes", "collision_meshes"),
    ] if os.path.exists(d[0])],
    hiddenimports=[],
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="bot",
    console=True,
    upx=False,
)
