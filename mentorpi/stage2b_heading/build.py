"""Build an isolated follow-up from the frozen Fit archive."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED, ZipInfo
import hashlib, ast
P=Path(__file__).resolve().parent
parent=P.parent/'stage2b_fit'/'MentorPiStage2BFit.pyz'
assert hashlib.sha256(parent.read_bytes()).hexdigest()=='d7786a5d36e333ae8c62a22551641197191a28bafd025a6694004d640ef5625e'
with ZipFile(parent) as z:
    files={n:z.read(n) for n in z.namelist()}
for p in (P/'overrides').glob('*.py'):
    files[p.name]=p.read_bytes()
files['PAPER_DIFFERENCES.md']=(P/'PAPER_DIFFERENCES.md').read_bytes()
out=P/'MentorPiStage2BHeading.pyz'
with ZipFile(out,'w',compression=ZIP_DEFLATED) as z:
    for name,data in sorted(files.items()):
        if name.endswith('.py'): ast.parse(data,feature_version=(3,10))
        e=ZipInfo(name,date_time=(2026,12,18,0,0,0));e.compress_type=ZIP_DEFLATED
        z.writestr(e,data)
print(hashlib.sha256(out.read_bytes()).hexdigest(),out.name)
