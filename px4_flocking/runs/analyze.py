import csv, math, sys
R=6371000.0
def ne(lat1,lon1,lat2,lon2):
    return (math.radians(lat2-lat1)*R, math.radians(lon2-lon1)*R*math.cos(math.radians(lat1)))
def f(x):
    try: return float(x)
    except: return None
def run(path, loss=False):
    rows=list(csv.DictReader(open(path)))
    for r in rows:
        for k in r:
            if k not in('phase','follower_mode'): r[k]=f(r[k])
    print('=====',path,len(rows),'rows')
    ts=[r['t'] for r in rows]; dts=[b-a for a,b in zip(ts,ts[1:])]
    print('rate %.2f Hz (dur %.2f s, max dt %.3f)'%((len(rows)-1)/(ts[-1]-ts[0]),ts[-1]-ts[0],max(dts)))
    # independent separation
    m=(1e9,None,None)
    for r in rows:
        if r['leader_lat'] is None or r['follower_lat'] is None: continue
        n,e=ne(r['leader_lat'],r['leader_lon'],r['follower_lat'],r['follower_lon'])
        s=math.sqrt(n*n+e*e+(r['follower_alt']-r['leader_alt'])**2)
        if s<m[0]: m=(s,r['t'],r['phase'])
    print('min sep recomputed %.3f m at t=%.2f (%s); logged min %.3f'%(m[0],m[1],m[2],min(r['separation_m'] for r in rows if r['separation_m'] is not None)))
    cr=[r for r in rows if r['phase']=='cruise']
    fol=[r for r in cr if r['follower_mode']=='follow' and r['follower_error_m'] is not None]
    # independent error: follower vs target
    errs=[]
    for r in fol:
        n,e=ne(r['target_lat'],r['target_lon'],r['follower_lat'],r['follower_lon']); errs.append(math.hypot(n,e))
    print('cruise follow rows %d/%d: err mean %.3f max %.3f (logged mean %.3f)'%(len(fol),len(cr),sum(errs)/len(errs),max(errs),sum(r['follower_error_m'] for r in fol)/len(fol)))
    print('cruise t %.2f..%.2f dur %.2f s'%(cr[0]['t'],cr[-1]['t'],cr[-1]['t']-cr[0]['t']))
    sp=[math.hypot(r['leader_vn'],r['leader_ve']) for r in cr]
    d=ne(cr[0]['leader_lat'],cr[0]['leader_lon'],cr[-1]['leader_lat'],cr[-1]['leader_lon'])
    print('leader mean speed (vel) %.2f m/s, max %.2f; displacement/dur %.2f m/s'%(sum(sp)/len(sp),max(sp),math.hypot(*d)/(cr[-1]['t']-cr[0]['t'])))
    print('mean cruise alt L %.2f F %.2f'%(sum(r['leader_alt'] for r in cr)/len(cr),sum(r['follower_alt'] for r in cr)/len(cr)))
    hd=[r for r in rows if r['phase']=='hold']
    print('leader dist to B: end of hold %.3f, final row %.3f; follower err end of hold %.3f'%(hd[-1]['leader_dist_to_b_m'],rows[-1]['leader_dist_to_b_m'],hd[-1]['follower_error_m']))
    last=rows[-1]; print('final: phase %s inair L/F %d/%d armed %d/%d'%(last['phase'],last['leader_in_air'],last['follower_in_air'],last['leader_armed'],last['follower_armed']))
    if loss:
        # freeze: leader_age_s starts growing monotonically past 0.1 and reaches >1
        st=[i for i,r in enumerate(rows) if r['phase']!='preflight' and r['leader_age_s']>1.0]
        i1,i2=st[0],st[-1]
        i0=i1
        while i0>0 and rows[i0-1]['leader_age_s']<rows[i0]['leader_age_s'] and rows[i0-1]['leader_age_s']>0.06: i0-=1
        tf=rows[i1]['t']-rows[i1]['leader_age_s']
        print('freeze ~t=%.2f (age-derived), first stale row t=%.2f, last stale t=%.2f, resume t=%.2f'%(tf,rows[i1]['t'],rows[i2]['t'],rows[i2+1]['t']))
        fs=lambda r: math.hypot(r['follower_vn'],r['follower_ve'])
        slow=[r['t'] for r in rows[i1:i2+1] if fs(r)<0.5]
        print('follower first <0.5 m/s at t=%s (%.2f s after stale)'%(slow[0],slow[0]-rows[i1]['t']) if slow else 'never <0.5')
        w=[(fs(r),r['t']) for r in rows if rows[i1]['t']+2<=r['t']<=rows[i2]['t']]
        print('max follower speed in [stale+2s, resume) %.3f at t=%.2f'%max(w))
        for r in rows[i1-25:i2+120:10]:
            print('  t=%.2f mode=%s age=%.2f fspd=%.2f lspd=%.2f err=%s'%(r['t'],r['follower_mode'],r['leader_age_s'],fs(r),math.hypot(r['leader_vn'],r['leader_ve']),'%.2f'%r['follower_error_m'] if r['follower_error_m'] is not None else '-'))
        after=rows[i2+1:]
        pk=max((fs(r),r['t']) for r in after if r['t']<rows[i2+1]['t']+10)
        print('catch-up: max follower speed after resume %.2f m/s at t=%.2f (overshoot over 3 m/s cruise: %.2f)'%(pk[0],pk[1],pk[0]-3.0))
        # also overshoot past slot: along-track component of error sign
        conv=None
        for j,r in enumerate(after):
            if r['follower_error_m'] is not None and all(x['follower_error_m'] is not None and x['follower_error_m']<1.0 for x in after[j:j+20]):
                conv=r['t'];break
        print('error at resume %.2f m, max err after resume %.2f; re-converged <1 m (held 1 s) at t=%s (%.2f s after resume)'%(after[0]['follower_error_m'],max(r['follower_error_m'] for r in after[:200] if r['follower_error_m'] is not None),conv,conv-after[0]['t'] if conv else float('nan')))
        # along-track overshoot: follower ahead of target along north
        ov=[]
        for r in after[:200]:
            n,e=ne(r['target_lat'],r['target_lon'],r['follower_lat'],r['follower_lon']); ov.append((n,r['t']))
        print('max along-track (north) lead of follower vs target after resume %.2f m at t=%.2f'%max(ov))
run(sys.argv[1]); run(sys.argv[2],True)
