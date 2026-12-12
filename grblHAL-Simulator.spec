# PyInstaller recipe for a single-file Windows x64 release.
from importlib.metadata import distribution
from pathlib import Path
import sys


root = Path(SPECPATH)
pyinstaller = distribution("PyInstaller")
bootloader_license = next(file for file in pyinstaller.files if file.name == "COPYING.txt")
analysis = Analysis(
    [str(root / "app.py")],
    pathex=[str(root)],
    datas=[
        (str(root / "LICENSE"), "."),
        (str(root / "packaging" / "tcl-license.terms"), "licenses"),
        (str(root / "packaging" / "tk-license.terms"), "licenses"),
        (str(Path(sys.base_prefix) / "LICENSE.txt"), "licenses"),
        (str(pyinstaller.locate_file(bootloader_license)), "licenses"),
    ],
)
exe = EXE(
    PYZ(analysis.pure),
    analysis.scripts,
    analysis.binaries,
    analysis.datas,
    name="grblHAL-Simulator",
    console=False,
    upx=False,
)
