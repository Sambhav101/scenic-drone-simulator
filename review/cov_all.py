import subprocess, sys, csv
from concurrent.futures import ThreadPoolExecutor
names=[r['trace_file'].split('/')[1][:-5] for r in csv.DictReader(open('results/vacuum/runs.csv'))]
stored={r['trace_file'].split('/')[1][:-5]:float(r['coverage_at_300s']) for r in csv.DictReader(open('results/vacuum/runs.csv'))}
def run(a):
    n,m=a
    try:
        o=subprocess.run(['./venv/bin/python','review/cov_one.py',n,m],capture_output=True,text=True,timeout=150).stdout.split()
        return n,m,int(o[2]),float(o[3]),o[4]
    except subprocess.TimeoutExpired:
        return n,m,None,None,'TIMEOUT>150s'
with ThreadPoolExecutor(6) as ex:
    res=list(ex.map(run,[(n,m) for n in names for m in ('filter','raw')]))
d={}
for n,m,k,c,t in res: d.setdefault(n,{})[m]=(k,c,t)
maxf=0;diffs=[]
for n in names:
    f=d[n]['filter']; r=d[n]['raw']
    maxf=max(maxf,abs(f[1]-stored[n]))
    if r[1] is None: print(n,'raw TIMEOUT; filter pts',f[0],'cov',f[1]); continue
    diffs.append((abs(f[1]-r[1]),n,f,r))
diffs.sort(reverse=True)
print('max |my filtered - stored| over 150:',maxf)
print('raw finished:',len(diffs),'of',len(names))
for x in diffs[:8]: print(x)
print('flips of pass/fail due to filter:',[x[1] for x in diffs if (x[2][1]>1/3)!=(x[3][1]>1/3)])
for n in ['vacuum_d05_t000_i01','vacuum_d05_t004_i08','vacuum_d05_t000_i03','vacuum_d05_t002_i03']: print(n,stored[n],d[n])
