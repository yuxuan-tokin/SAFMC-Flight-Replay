"""ESP telemetry only. Vicon is used for registration and display."""
from pathlib import Path
import os, json, ctypes as C, math, subprocess
import numpy as np
import pandas as pd
import native as nat

D=Path(os.environ.get('DRONE8_DATA',Path.home()/'Downloads/drone8_flight_dataset_20261211/drone8_flight_dataset_20261211'))
case=os.getenv('HEADING_CASE','zero')
if case not in ('zero','wall','fitted'): raise ValueError(case)
def heading(i):
    if case=='fitted': return start(i)['yaw_deg']
    return 2.5 if case=='wall' and i==40 else 0.
out=nat.here/'results'/case
out.mkdir(exist_ok=True,parents=True)
keys='missing changed unlocked invalid_time stale unbracketed gap invalid_motion projected fallback capped outside_band in_range clear_zone blocked too_few spread clear_column under_two_directions potential_shortfall att_bracket att_unbracketed att_gap pos_bracket pos_unbracketed pos_gap'.split()

def folder(i):
    return next((D/'runs').glob(f'{i:02}_*'))

def start(i):
    return json.loads((folder(i)/'start_pose.json').read_text())['frames']['vicon']['start']

base=start(39)
a=math.radians(heading(39))
def world(x,y):
    u=x-base['x_m']
    v=y-base['y_m']
    return np.array([np.cos(a)*u+np.sin(a)*v,np.sin(a)*u-np.cos(a)*v]).T

def vicon(i,t,t0,end):
    # Fit the lower envelope of packet arrivals, allowing ESP/laptop clock skew.
    x=(t.esp_send_us.to_numpy()-t0)/1e6
    y=t.host_receive_ns.to_numpy()/1e9
    bins=pd.DataFrame(dict(x=x,d=y-x)).groupby(np.floor(x/5)).agg({'x':'median','d':lambda s:s.quantile(.05)})
    m,b=np.polyfit(bins.x,bins.d,1)
    v=pd.read_csv(folder(i)/'vicon/vicon.csv',usecols=['capture_unix_ns','subject','occluded','x_m','y_m'])
    v=v[v.subject=='safmc_drone1'].sort_values('capture_unix_ns').copy()
    v['sec']=(v.capture_unix_ns/1e9-b)/(1+m)
    v=v[(v.sec>=0)&(v.sec<=end)].copy()
    xy=v[['x_m','y_m']].where(v.occluded==0)
    med=xy.rolling(61,center=True,min_periods=1).median()
    ok=(np.linalg.norm(xy-med,axis=1)<=.25)&(v.occluded==0)
    win=xy.set_index(pd.to_timedelta(v.sec,unit='s')).rolling('2s',center=True,min_periods=1).median()
    ok &= np.linalg.norm(xy.to_numpy()-win.to_numpy(),axis=1)<.45
    v['segment']=(~ok|(v.sec.diff()>.06)|(xy.diff().abs().max(axis=1)>.12)).cumsum()
    points=[]
    for _,g in v[ok].groupby('segment'):
        if len(g)<3: continue
        z=g
        points.append(np.column_stack([z.sec,world(z.x_m,z.y_m)]).round(4).tolist())
    return points,dict(clock_ppm=round(m*1e6,2),vicon_samples=len(v),occluded=int((v.occluded!=0).sum()),
                       vicon_other_excluded=int((~ok&(v.occluded==0)).sum()),host_start=b)

def prepare(i,audit):
    p=folder(i)/'experiment'
    t=pd.read_csv(p/'telemetry.csv').sort_values('esp_send_us')
    r=pd.read_csv(p/'tof.csv').sort_values('read_end_us')
    assert t.boot_id.nunique()==1 and set(r.boot_id)==set(t.boot_id) and (t.q_from_px4==1).all()
    assert (r.side==8).all() and (r.hz==15).all()
    integ=int(t.tof_integration_ms.iloc[0] if 'tof_integration_ms' in t else json.loads((p/'run.json').read_text())['tof_integration_ms'])
    if 'tof_integration_ms' in t: assert t.tof_integration_ms.nunique()==1
    times=t.esp_send_us.to_numpy()
    t0=int(times[np.where(t.px4_armed==1)[0][0]])
    stop=int(t.loc[(t.esp_send_us>t0)&(t.px4_armed==0),'esp_send_us'].min() if ((t.esp_send_us>t0)&(t.px4_armed==0)).any() else times[-1])
    arr=lambda names:t[names.split()].to_numpy(dtype=float)
    raw=np.ascontiguousarray(arr('px4_pos_boot_ms ned_x ned_y ned_vx ned_vy'))
    corrected=np.empty((len(raw),3))
    audit.odometry(raw.ctypes.data,len(raw),corrected.ctypes.data)
    xy=corrected[:,:2]
    reset=np.diff(corrected[:,2],prepend=0)>0
    data=np.column_stack([times,xy,arr('heading_rad clock_offset_us sync_locked px4_armed')])
    streams=[]
    for j,s in enumerate(['pos','att']):
        ms=t['px4_'+s+'_boot_ms']
        avail=times  # conservative upper bound for both streams
        vals=arr('q_w q_x q_y q_z') if j else np.column_stack([xy,np.zeros_like(xy)])
        streams.append(np.column_stack([avail,np.full(len(t),j),ms,vals])[(ms>0)&~ms.duplicated()])
    history=np.vstack(streams)
    history=history[history[:,0].argsort()]
    bysensor=[]
    for s in range(8):
        z=r[r.sensor==s].copy()
        z['integration']=integ
        cols='read_end_us previous_not_ready_us ready_after_us flags clock_offset_us sync_locked hz integration'.split()
        cols+=[f'{field}_{j:02}' for field in ['distance_mm','status'] for j in range(64)]
        bysensor.append(z[cols].to_numpy(dtype=float))
    nodes=[]
    now=t0
    ages=arr('px4_pos_age_ms px4_att_age_ms').max(axis=1)
    while len(nodes)<64 and now+400000<=stop:
        u=times.searchsorted(now,'right')-1
        if now-times[u]+1000*ages[u]>250000 or not np.isfinite(data[u,1:4]).all():
            now+=50000
            continue
        ts=now+np.arange(5)*80000
        st=data[times.searchsorted(ts,'right')-1].copy()
        st[:,0]=ts
        fr=np.zeros((5,8,136))
        for j,z in enumerate(bysensor):
            w=z[:,0].searchsorted(ts,'right')-1
            fr[w>=0,j]=z[w[w>=0]]
        tr=history[(history[:,0]>=now-2500000)&(history[:,0]<=now+380000)]
        assert all(np.isfinite(x).all() for x in (fr,st,tr))
        nodes.append((int((now-t0)//1000),st,fr,tr))
        now+=1500000
    idx=reset&(times>=t0)&(times<=nodes[-1][0]*1000+t0+400000)
    meta=dict(integration_ms=integ,resets=int(idx.sum()),long_gap_resets=int((idx&(t.px4_pos_boot_ms.diff()>500)).sum()))
    initial=np.zeros(3,'f')
    view={}
    if i in [39,40]:
        assert len(nodes)==64
        ref=nodes[0][1][0]
        origin=start(i)
        theta=a-math.radians(heading(i))-ref[3]
        c,s=math.cos(theta),math.sin(theta)
        R=np.array([[c,-s],[s,c]])
        initial[:2]=world(origin['x_m'],origin['y_m'])-R@ref[1:3]
        initial[2]=theta
        end=nodes[-1][0]/1000+.4
        truth,clock=vicon(i,t,t0,end)
        meta.update(clock)
        meta['start_yaw_deg']=heading(i)
        sec=(times-t0)/1e6
        ix=(sec>=0)&(sec<=end)&~t.px4_pos_boot_ms.duplicated()
        view=dict(truth=truth,raw=np.column_stack([sec[ix],raw[ix,1:3]@R.T+initial[:2]]).round(4).tolist(),px=np.column_stack([sec[ix],xy[ix]@R.T+initial[:2]]).round(4).tolist())
    return nodes,initial,meta,view

def capture(l,k,node,initial):
    ms,st,fr,tr=node
    z=np.zeros(len(keys),'i')
    hits=l.capture(k,st.ctypes.data,fr.ctypes.data,tr.ctypes.data,len(tr),z.ctypes.data,initial.ctypes.data)
    assert z[:9].sum()==40 and z[11:15].sum()==64*z[8] and hits+z[15:18].sum()==8*z[8]
    return dict(node=k,ms=ms,hits=hits,**dict(zip(keys,z.tolist())))

def state(l,count,shared):
    rec=C.create_string_buffer(1436)
    poses=[]
    for j in range(count):
        l.export_node(j,rec)
        poses.append(np.frombuffer(rec,'f',3).astype(float).round(5).tolist())
    packed=np.zeros(102400,'B')
    l.render(count,shared,packed.ctypes.data)
    cells=((packed[:,None]>>np.arange(0,8,2))&3).ravel()
    assert cells.max()<=2
    # Lossless run lengths for offline map playback.
    edges=np.r_[0,np.where(np.diff(cells)!=0)[0]+1,len(cells)]
    runs=np.column_stack([edges[:-1],edges[1:]-edges[:-1],cells[edges[:-1]]])
    return dict(poses=poses,grid=runs[runs[:,2]!=0].tolist(),occupied=int((cells==2).sum()),free=int((cells==1).sum()))

def compare(pair,shared):
    libs=[nat.instance('shared' if shared else 'solo',i) for i in range(2)]
    counts=[0,0]
    net=nat.network()(libs,np.zeros((2,2400,3)),0,False) if shared else None
    if net: net.count=counts
    frames=[[],[]]
    updates=[[],[]]
    events=sorted((node[0]+400,i,k,node) for i,(nodes,*_) in enumerate(pair) for k,node in enumerate(nodes))
    for event,(ms,i,k,node) in enumerate(events):
        if net: net.advance(ms,counts)
        l=libs[i]
        row=capture(l,k,node,pair[i][1])
        assert row==pair[i][3]['nodes'][k]
        assert l.add_node(k)==k
        counts[i]+=1
        stats=np.zeros(2,'i')
        ok=l.solve(k+1,0,stats.ctypes.data) if (k+1)%5==0 else None
        frames[i].append(dict(ms=ms,commit=ok,peer=int(stats[0]),local=int(stats[1])))

        # Sample after the reliable handoff window, before any next node.
        if event+1<len(events) and events[event+1][0]==ms: continue
        sample=min(ms+300,events[event+1][0] if event+1<len(events) else ms+300)
        if net: net.advance(sample,counts)
        for j in range(2):
            if counts[j] and (shared or frames[j][-1]['ms']==ms):
                updates[j].append(dict(**frames[j][-1],sample=sample,**state(libs[j],counts[j],shared)))
    if net:
        assert len(net.received)==128 and net.stats['total_lost']==0
        print('Reliable deliveries',len(net.received))
    return updates,({x:y for x,y in net.stats.items() if not x.startswith(('near','mid','far'))} if net else {})

def main():
    nat.build()
    audit=nat.instance('audit',0)
    pair=[]
    rows=[]
    summary=[]
    for f in sorted((D/'runs').glob('*/experiment/tof.csv')):
        i=int(f.parent.parent.name[:2])
        if i not in (39,40): continue
        first=pd.read_csv(f,nrows=1)
        if first.empty or first.side.iloc[0]!=8: continue
        nodes,initial,meta,view=prepare(i,audit)
        assert meta['resets']==0 and view['raw']==view['px']
        obs=[capture(audit,k,n,initial) for k,n in enumerate(nodes)]
        rows.extend(dict(flight=i,**x) for x in obs)
        totals={key:sum(x[key] for x in obs) for key in ['hits',*keys]}
        info=dict(flight=i,nodes=len(obs),**meta,**totals,empty=sum(x['hits']==0 for x in obs),below15=sum(x['hits']<15 for x in obs))
        summary.append(info)
        print(i,len(obs),totals['projected'],totals['hits'],nodes[-1][0],flush=True)
        if i in (39,40):
            view.update(nodes=obs,info=info)
            pair.append((nodes,initial,meta,view))
    pd.DataFrame(rows).to_csv(out/'nodes.csv',index=False)
    pd.DataFrame(summary).to_csv(out/'flights.csv',index=False)
    solo,_=compare(pair,False)
    group,radio=compare(pair,True)
    walls=json.loads((D/'common/maps/viconroom_measured.json').read_text())['segments']
    doc=dict(walls=[[w['p0'],w['p1']] for w in walls],radio=radio,flights=[p[3] for p in pair],solo=solo,group=group,
             core=subprocess.check_output(['git','-C',nat.src,'rev-parse','HEAD'],text=True).strip())

    for name in ['solo','group']:
        for i,run in enumerate(doc[name]):
            print(name,i,run[-1]['occupied'],run[-1]['free'],len({x['ms'] for x in run if x['commit']}),[x['peer'] for x in run if x['commit']][-1:])
    assert group[0][-1]['grid']==group[1][-1]['grid']
    assert solo[0][-1]['poses']==group[0][-1]['poses']
    assert any(x['peer'] for x in group[1]) and not any(x['peer'] for x in group[0])
    scores=[]
    for i,(nodes,initial,meta,v) in enumerate(pair):
        ts=np.array([node[0]/1000 for node in nodes])
        truth=np.full((len(ts),2),np.nan)
        for segment in v['truth']:
            z=np.asarray(segment)
            valid=(ts>=z[0,0])&(ts<=z[-1,0])
            for j in (0,1):
                truth[valid,j]=np.interp(ts[valid],z[:,0],z[:,j+1])
        co,si=np.cos(initial[2]),np.sin(initial[2])
        raw=np.array([node[1][0,1:3] for node in nodes])@np.array([[co,si],[-si,co]])+initial[:2]
        def rms(x):
            return round(100*np.sqrt(np.nanmean(np.sum((x-truth)**2,axis=1))),3)
        for label,run in [('independent',solo),('collaborative',group)]:
            final=run[i][-1]
            commits={x['ms']:x for x in run[i] if x['commit']}
            scores.append(dict(scenario=case,flight=i+39,heading_deg=heading(i+39),mode=label,
                scored=int(np.isfinite(truth[:,0]).sum()),px4_cm=rms(raw),slam_cm=rms(np.array(final['poses'])[:,:2]),
                occupied=final['occupied'],free=final['free'],commits=len(commits),peer_factors=list(commits.values())[-1]['peer']))
    pd.DataFrame(scores).to_csv(out/'scores.csv',index=False)
    publish(doc)

def publish(doc):
    template=nat.here/'viewer.html'
    if template.exists():
        (out/'replay.html').write_text(template.read_text(encoding='utf8').replace('__CASE__',case).replace('__DATA__',json.dumps(doc,allow_nan=False,separators=(',',':'))),encoding='utf8')

if __name__=='__main__': main()
