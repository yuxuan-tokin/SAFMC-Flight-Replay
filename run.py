import os,subprocess,sys
from pathlib import Path
import pandas as pd
import native
root=Path(__file__).resolve().parent
for path,rev in [(native.src,'7b34e73d47003e1d631d6deea1efc6e50572e9e0'),(native.repo,(root/'sim-revision.txt').read_text().strip())]:
    actual=subprocess.check_output(['git','-C',path,'rev-parse','HEAD'],text=True).strip()
    if actual!=rev: raise RuntimeError(f'Expected {rev} at {path}, got {actual}')
tables=[]
for case in ('zero','wall','fitted'):
    subprocess.run([sys.executable,root/'replay.py'],env=dict(os.environ,HEADING_CASE=case),check=True)
    tables.append(pd.read_csv(root/'results'/case/'scores.csv'))
pd.concat(tables).to_csv(root/'scores.csv',index=False)

