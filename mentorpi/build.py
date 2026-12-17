"""Verify the lab artifact or build a separate development zipapp."""
import argparse
import ast
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parent
FROZEN = ROOT / "MentorPiAlign.pyz"
DIGEST = "257c108446c891616754b90f671d1d9487c1ae00365c1ae10cdb2cf42a4096c9"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    files = sorted((ROOT / "src").glob("*.py"))
    for path in files:
        ast.parse(path.read_text(encoding="utf-8"), feature_version=(3, 10))
    files.append(ROOT / "PAPER_DIFFERENCES.md")
    if args.verify:
        if sha256(FROZEN.read_bytes()).hexdigest() != DIGEST:
            raise SystemExit("Hardware baseline checksum mismatch")
        with ZipFile(FROZEN) as archive:
            if sorted(archive.namelist()) != sorted(p.name for p in files):
                raise SystemExit("Archive inventory mismatch")
            for path in files:
                if archive.read(path.name) != path.read_bytes():
                    raise SystemExit(f"Source differs from baseline in {path.name}")
        print("Verified frozen archive and matching source")
        return
    out = ROOT / "build" / "MentorPiDev.pyz"
    out.parent.mkdir(exist_ok=True)
    with ZipFile(out, "w", ZIP_DEFLATED) as archive:
        for path in files:
            archive.write(path, path.name)
    print(out)


if __name__ == "__main__":
    main()
