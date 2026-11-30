import csv, glob, json, math, os, re, statistics as st
R='results/vacuum'
runs=list(csv.DictReader(open(f'{R}/runs.csv')))
rob={(r['num_toys'],r['iteration']):r for r in csv.DictReader(open(f'{R}/robustness.csv'))}
print('runs',len(runs),'rob',len(rob))
def wilson(k,n,z=1.959964):
    p=k/n; d=1+z*z/n; c=(p+z*z/(2*n))/d; h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return c-h,c+h
per={}
maxdiff=0; steps=set(); durs=set(); last=set(); ns=set(); seeds={}
metaseed_mismatch=0
for r in runs:
    rows=list(csv.reader(open(f"{R}/{r['coverage_series_file']}")))[1:]
    t=[float(a) for a,b in rows]; c=[float(b) for a,b in rows]
    inh=[(ti,ci) for ti,ci in zip(t,c) if ti<=300]
    myrob=max(ci for ti,ci in inh)-1/3
    cov300=inh[-1][1]
    last.add(inh[-1][0]); ns.add(len(inh)); durs.add(t[-1])
    steps|={round(b-a,2) for a,b in zip(t,t[1:])}
    stored=float(rob[(r['num_toys'],r['iteration'])]['robustness'])
    maxdiff=max(maxdiff,abs(stored-myrob))
    assert abs(cov300-float(r['coverage_at_300s']))<1e-9
    sat=rob[(r['num_toys'],r['iteration'])]['satisfied']
    assert (sat=='True')==(myrob>0),(r,myrob)
    m=json.load(open(f"{R}/episode_meta/"+os.path.basename(r['trace_file']).replace('.json','.meta.json')))
    if str(m.get('seed'))!=r['seed']: metaseed_mismatch+=1
    per.setdefault(int(r['num_toys']),[]).append((cov300,myrob,int(r['seed'])))
print('max |stored-my| robustness',maxdiff,'steps',steps,'durations',durs,'last t',last,'n in horizon',ns,'seed mismatches vs meta',metaseed_mismatch)
tot=0; low=0
for k in sorted(per):
    v=per[k]; n=len(v); f=sum(1 for a,b,s in v if b<=0); tot+=f
    l6=sum(1 for a,b,s in v if a<1/6); low+=l6
    l6f=sum(1 for a,b,s in v if a<1/6 and b<=0)
    rb=[b for a,b,s in v]
    lo,hi=wilson(f,n)
    print(k,n,'fail',f,'meancov %.4f'%st.mean(a for a,b,s in v),'meanrob %+.4f'%st.mean(rb),'se %.4f'%(st.stdev(rb)/math.sqrt(n)),'wilson %.3f-%.3f'%(lo,hi),'min %+.3f max %+.3f'%(min(rb),max(rb)),'cov<1/6:',l6,l6f,'seeds',min(s for a,b,s in v),max(s for a,b,s in v),len({s for a,b,s in v}))
print('total fail',tot,'cov<1/6',low)
allf=sorted(a for k in per for a,b,s in per[k] if b<=0)
print('failed coverages',['%.3f'%a for a in allf])
allr=sorted(a for k in per for a,b,s in per[k])
print('all coverages sorted (every 5th)',['%.2f'%a for a in allr][::5])
# sampling step from meta
m=json.load(open(glob.glob(f'{R}/episode_meta/*.json')[0])); print({k:(v if not isinstance(v,(list,dict)) else str(v)[:150]) for k,v in m.items()})
