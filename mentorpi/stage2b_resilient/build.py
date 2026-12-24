"""Build against the tested base-weight reversal V2 archive, never mutate it."""
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED,ZipInfo
import ast,hashlib,subprocess,sys
ROOT=Path(__file__).resolve().parent
BASE=ROOT.parent
subprocess.run([sys.executable,str(BASE/'build.py'),'--verify'],check=True)
parent=BASE/'stage2b_reversal_v2'/'MentorPiStage2BReversalV2BaseWeights.pyz'
assert hashlib.sha256(parent.read_bytes()).hexdigest()=='e4c3caf61002541af21e8afe6f89f79576ca53e408cd8d4f53671cd4f2c23933'
with ZipFile(parent) as z:
    files={n:z.read(n) for n in z.namelist()}
files.update({p.name:p.read_bytes() for p in (ROOT/'overrides').glob('*.py')})
files['PAPER_DIFFERENCES.md']=(ROOT/'PAPER_DIFFERENCES.md').read_bytes()
for name,data in files.items():
    if name.endswith('.py'):ast.parse(data,feature_version=(3,10))
out=ROOT/'MentorPiStage2BResilient.pyz'
with ZipFile(out,'w',compression=ZIP_DEFLATED) as z:
    for name,data in sorted(files.items()):
        e=ZipInfo(name,date_time=(2026,12,17,0,0,0));e.compress_type=ZIP_DEFLATED
        z.writestr(e,data)
print(hashlib.sha256(out.read_bytes()).hexdigest(),out.name)
