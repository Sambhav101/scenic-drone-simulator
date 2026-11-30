import csv, json, math
for batch in ['direct','flyover_45m']:
    B=f'results/drone/{batch}'
    fl=list(csv.DictReader(open(f'{B}/flights.csv')))
    rb={int(r['flight']):r for r in csv.DictReader(open(f'{B}/robustness.csv'))}
    out=[]
    dts=set(); 
    for f in fl:
        i=int(f['flight'])
        rows=list(csv.DictReader(open(f'{B}/flights/flight_{i:03d}/trace.csv')))
        t=[float(r['sim_time']) for r in rows]; d=[float(r['dist_nearest_obstacle']) for r in rows]; g=[float(r['dist_goal']) for r in rows]
        touch=[int(r['touching_obstacle']) for r in rows]
        dts|={round(b-a,4) for a,b in zip(t,t[1:])}
        saf=min(d)-0.5; rea=1-min(g); rob=min(saf,rea)
        ft=next((k for k,x in enumerate(touch) if x),None)
        kd=d.index(min(d)); kg=g.index(min(g))
        s=rb[i]
        assert abs(saf-float(s['safety']))<1e-4 and abs(rea-float(s['reach']))<1e-4 and abs(rob-float(s['robustness']))<1e-4,(i,saf,rea,s)
        assert (s['satisfied']=='True')==(rob>0)
        sc=json.load(open(f'{B}/flights/flight_{i:03d}/scene.json'))
        # which obstacle touched, from trace
        tn=rows[ft]['nearest_obstacle'] if ft is not None else None
        out.append(dict(i=i,seed=int(f['seed']),saf=saf,rea=rea,rob=rob,n=len(rows),T=t[-1],ft=ft,tft=(t[ft] if ft is not None else None),kd=kd,kg=kg,mind=min(d),ming=min(g),touched=f['touched_obstacle'],tn=tn,nb=len([o for o in sc['obstacles'] if o['name'].startswith('building')]),stray=float(s['sideways_stray_m']),flags=(f['arrived'],f.get('touched','False'),f['crashed']),end=f['end_reason'],rule=f.get('crash_rule',''),delb=s['delivery_building'],sc=sc,rows=None))
    print('==',batch,'n',len(out),'seeds',min(o['seed'] for o in out),max(o['seed'] for o in out),'dt',dts,'nbuild',{o['nb'] for o in out})
    sat=[o for o in out if o['rob']>0]; vio=[o for o in out if o['rob']<=0]
    print('sat',len(sat),'vio',len(vio),'safety failed',sum(o['saf']<=0 for o in out),'reach failed',sum(o['rea']<=0 for o in out),'both',sum(o['saf']<=0 and o['rea']<=0 for o in out))
    rg=lambda L,k:(('%.4f..%.4f'%(min(o[k] for o in L),max(o[k] for o in L))) if L else '-')
    print('rob all',rg(out,'rob'),'sat',rg(sat,'rob'),'vio',rg(vio,'rob'))
    print('saf sat',rg(sat,'saf'),'vio',rg(vio,'saf'),'| reach sat',rg(sat,'rea'),'vio',rg(vio,'rea'))
    print('mind sat',rg(sat,'mind'),'vio',rg(vio,'mind'),'| T',rg(out,'T'),'rows',rg(out,'n'))
    print('flags arrived',sum(o['flags'][0]=='True' for o in out),'touched',sum(o['flags'][1]=='True' for o in out),'crashed',sum(o['flags'][2]=='True' for o in out), 'end reasons',{(o['end'],o['rule']) for o in out})
    print('stray sat',rg(sat,'stray'))
    print('sat robustness values',sorted(round(o['rob'],2) for o in sat), sorted(round(o['rob'],4) for o in sat))
    print('vio rob == reach for all:',all(o['rob']==o['rea'] for o in vio))
    if vio:
        own=[o for o in vio if o['touched']==o['delb']]; oth=[o for o in vio if o['touched']!=o['delb']]
        print('hit delivery',len(own),[o['i'] for o in own],'ming',rg(own,'ming'),'| other',len(oth),[o['i'] for o in oth],'ming',rg(oth,'ming'))
        print('delivery building names',{o['delb'] for o in out},'touched(flights.csv) vs trace nearest at first touch mismatches',[(o['i'],o['touched'],o['tn']) for o in vio if o['touched']!=o['tn']])
        print('closest obstacle after first touch',sum(o['kd']>o['ft'] for o in vio),[o['i'] for o in vio if o['kd']>o['ft']],' at-or-after',sum(o['kd']>=o['ft'] for o in vio))
        print('closest goal after first touch',sum(o['kg']>o['ft'] for o in vio),[o['i'] for o in vio if o['kg']>o['ft']])
        print('first-touch times vs flights.csv ok')
        p=json.load(open(f'{B}/predicted_route_clearance_seeds_1000_1029.json'))
        print(type(p), (list(p.keys()) if isinstance(p,dict) else p[:2]))
        import pprint; pprint.pprint(p if not isinstance(p,dict) else {k:(v if not isinstance(v,list) else v[:2]) for k,v in p.items()},width=200,compact=True)
        vs={o['seed'] for o in vio}; print('violated seeds',sorted(vs))
