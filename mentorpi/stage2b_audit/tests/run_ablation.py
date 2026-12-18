"""Rebuild exact audit archive with 4x and 16x isolated tracking costs.
The temporary archives are never deployment candidates without validation."""
from zipfile import ZipFile,ZIP_DEFLATED
from pathlib import Path
import tempfile,sys,shutil,subprocess,json,argparse
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument('--output',type=Path,required=True)
p.add_argument('--seeds',type=int,nargs='+',default=[0])
a=p.parse_args()
with ZipFile(ROOT/'MentorPiStage2BLabAudit.pyz') as z:
    files={n:z.read(n) for n in z.namelist()}
results={}
with tempfile.TemporaryDirectory() as tmp:
    for tag,r,t in [('base',10,90),('terminal4x',10,360),('terminal16x',10,1440),('running4x',40,90),('running16x',160,90)]:
        d=Path(tmp)/tag/'mentorpi/stage2b';d.mkdir(parents=True)
        shutil.copytree(ROOT.parent/'stage2b'/'tests',d/'tests',dirs_exist_ok=True)
        shutil.copyfile(ROOT/'tests'/'run_matrix.py',d/'tests'/'run_matrix.py')
        src=files.copy()
        src['nmpc.py']=src['nmpc.py'].replace(b'RUN_WEIGHT = 10.',f'RUN_WEIGHT = {r}.'.encode()).replace(b'TERMINAL_WEIGHT = 90.',f'TERMINAL_WEIGHT = {t}.'.encode())
        with ZipFile(d/'MentorPiStage2B.pyz','w',compression=ZIP_DEFLATED) as z:
            for k,v in src.items():z.writestr(k,v)
        out=d/'matrix.json'
        subprocess.run([sys.executable,str(d/'tests'/'run_matrix.py'),'--seeds',*map(str,a.seeds),'--output',str(out)],check=False)
        results[tag]=json.loads(out.read_text())
a.output.write_text(json.dumps(results,indent=2)+'\n')
