"""Build Stage2B from immutable Align sources plus explicit experimental overlays."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED, ZipInfo
import ast, hashlib, subprocess, sys
ROOT=Path(__file__).resolve().parent
BASE=ROOT.parent
subprocess.run([sys.executable,str(BASE/'build.py'),'--verify'],check=True)
files={p.name:p for p in (BASE/'src').glob('*.py')}
files.update({p.name:p for p in (BASE/'stage2b'/'overrides').glob('*.py')})
parent=BASE/'stage2b'/'MentorPiStage2B.pyz'
if hashlib.sha256(parent.read_bytes()).hexdigest()!='450194664a6eaa37f56db1d6b91ebfa607511f0c603ac53a2eb56430e55734e5':
    raise SystemExit('Unexpected Stage2B parent archive checksum')
with ZipFile(parent) as z:
    for name,path in files.items():
        if z.read(name)!=path.read_bytes():raise SystemExit(f'Parent source mismatch: {name}')
files.update({p.name:p for p in (ROOT/'overrides').glob('*.py')})
files['PAPER_DIFFERENCES.md']=ROOT/'PAPER_DIFFERENCES.md'
for name,path in files.items():
    if name.endswith('.py'): ast.parse(path.read_text(),feature_version=(3,10))
out=ROOT/'MentorPiStage2BReversal.pyz'
with ZipFile(out,'w',compression=ZIP_DEFLATED) as z:
    for name,path in sorted(files.items()):
        entry=ZipInfo(name,date_time=(2026,12,17,0,0,0));entry.compress_type=ZIP_DEFLATED
        z.writestr(entry,path.read_bytes())
print(hashlib.sha256(out.read_bytes()).hexdigest(),out.name)
