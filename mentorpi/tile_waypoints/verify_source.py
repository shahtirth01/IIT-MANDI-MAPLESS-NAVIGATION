"""Compare the checked-in Run 2 modules with the frozen Python zipapp, offline."""
from pathlib import Path
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
SHARED = ("__main__.py", "visibility.py")


def main():
    files = {p.name: p for p in (HERE / "src").glob("*.py")}
    for name in SHARED:
        if name in files:
            raise SystemExit(f"Duplicate shared module: {name}")
        files[name] = HERE.parent / "src" / name
    with ZipFile(HERE / "MentorPiStage2BTileWaypoints15cm.pyz") as archive:
        modules = sorted(n for n in archive.namelist() if n.endswith(".py"))
        if modules != sorted(files):
            raise SystemExit("Module list differs from the tested package")
        for name, path in sorted(files.items()):
            source = path.read_bytes().replace(b"\r\n", b"\n")
            if source != archive.read(name).replace(b"\r\n", b"\n"):
                raise SystemExit(f"Source differs from the tested package: {name}")
            compile(source, name, "exec")
    print(f"Verified {len(modules)} Python modules against the Run 2 package.")


if __name__ == "__main__":
    main()
