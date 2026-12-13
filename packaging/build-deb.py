"""Build the architecture-independent Debian package."""

import ast
from io import BytesIO
from pathlib import Path, PurePosixPath
import tarfile


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = "grblhal-simulator"
INSTALL_DIR = f"usr/share/{PACKAGE}"


def tar_archive(files):
    archive = BytesIO()
    with tarfile.open(fileobj=archive, mode="w:xz", format=tarfile.USTAR_FORMAT) as tar:
        directories = {parent for name, _, _ in files for parent in PurePosixPath(name).parents}
        for directory in sorted(directories - {PurePosixPath(".")}):
            entry = tarfile.TarInfo(f"./{directory}")
            entry.type = tarfile.DIRTYPE
            entry.mode = 0o755
            entry.uname = entry.gname = "root"
            tar.addfile(entry)
        for name, contents, mode in files:
            entry = tarfile.TarInfo(f"./{name}")
            entry.size = len(contents)
            entry.mode = mode
            entry.uname = entry.gname = "root"
            tar.addfile(entry, BytesIO(contents))
    return archive.getvalue()


def write_ar_member(output, name, contents):
    header = f"{name + '/':<16}{0:<12}{0:<6}{0:<6}{0o100644:<8o}{len(contents):<10}`\n"
    output.write(header.encode("ascii"))
    output.write(contents)
    if len(contents) % 2:
        output.write(b"\n")


def main():
    module = ast.parse((ROOT / "app.py").read_text(encoding="utf-8"))
    version = next(ast.literal_eval(node.value) for node in module.body
                   if isinstance(node, ast.Assign)
                   and any(isinstance(target, ast.Name) and target.id == "APP_VERSION"
                           for target in node.targets))
    control = (
        f"Package: {PACKAGE}\nVersion: {version}\nArchitecture: all\n"
        "Maintainer: grblHALSim maintainers <jennib@users.noreply.github.com>\n"
        "Section: electronics\nPriority: optional\n"
        "Depends: python3 (>= 3.11), python3-tk\n"
        "Homepage: https://github.com/jennib/grblHALSim\n"
        "Description: Virtual grblHAL controller for CNC sender software\n"
    ).encode("utf-8")
    launcher = f'#!/bin/sh\nexec /usr/bin/python3 /{INSTALL_DIR}/app.py "$@"\n'
    desktop = (
        "[Desktop Entry]\nType=Application\nName=grblHAL Simulator\n"
        f"Exec={PACKAGE}\nTerminal=false\nCategories=Utility;\n"
    )
    sources = ("app.py", "machine_view.py", "simulator_session.py", "virtual_controller.py", "firmware_settings.py", "gcode.py", "LICENSE")
    files = [(f"{INSTALL_DIR}/{name}", (ROOT / name).read_bytes(), 0o644) for name in sources]
    files.extend([
        (f"usr/bin/{PACKAGE}", launcher.encode(), 0o755),
        (f"usr/share/applications/{PACKAGE}.desktop", desktop.encode(), 0o644),
        (f"usr/share/doc/{PACKAGE}/copyright", (ROOT / "LICENSE").read_bytes(), 0o644),
    ])
    destination = ROOT / "dist" / f"{PACKAGE}_{version}_all.deb"
    destination.parent.mkdir(exist_ok=True)
    with destination.open("wb") as output:
        output.write(b"!<arch>\n")
        write_ar_member(output, "debian-binary", b"2.0\n")
        write_ar_member(output, "control.tar.xz", tar_archive([("control", control, 0o644)]))
        write_ar_member(output, "data.tar.xz", tar_archive(files))
    print(destination)


if __name__ == "__main__":
    main()
