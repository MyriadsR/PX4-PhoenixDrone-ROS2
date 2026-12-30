"""Offline comparison of issued time law against the SDF base_link in Gazebo."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from pyulog import ULog
from path8 import Course
from xml.etree import ElementTree

def rms(a):
    return float(np.sqrt(np.mean(a**2)))

def interp(t,t0,values):
    return np.column_stack([np.interp(t,t0,v) for v in values.T])

def evaluate(where):
    folder=Path(where)
    cfg=json.loads((folder/'run.json').read_text())
    info=json.loads((folder/'timing.json').read_text())
    c=Course(cfg['speed'],cfg['laps'],cfg['fixed'])
    r=c.reference
    a=np.load(folder/'samples.npz')
    q,d=a['pose'],a['debug']
    t0=info['start_wall']
    t=q[:,0]-t0
    w,x,y,z=q[:,5:9].T
    body_z=np.column_stack((2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))
    tilt=np.degrees(np.arccos(np.clip(body_z[:,2],-1,1)))
    base=ElementTree.parse(cfg['model']).find('.//link[@name="base_link"]/pose')
    offset=np.fromstring(base.text,sep=' ')
    assert np.allclose(np.delete(offset,2),0)
    enu=q[:,2:5]+offset[2]*body_z
    enu-=enu[(t>=-.5)&(t<0)].mean(axis=0)
    ned=enu[:,[1,0,2]]*[1.,1.,-1.]
    duration=min(c.total_duration,t[-1]-c.start,d[-1,0]-t0-c.start)
    if duration<=0:print('No track',folder);return
    s=np.arange(0,duration,.01)
    times=s+c.start
    truth=interp(times,t,ned)
    path=np.array([c.sample(float(sec)).position for sec in s])
    err=truth-path
    e=np.linalg.norm(err[:,:2],axis=1)
    u=np.linspace(0,2*np.pi,40001)
    curve=r.scale*(np.cos(u)/(1+np.sin(u)**2))[:,None]*np.stack([np.ones_like(u),np.sin(u)],axis=1)
    distance=cKDTree(curve).query(truth[:,:2]-c.center[:2])[0]
    count=int(np.floor((duration+1e-6)/c.lap_time))
    track=d[(d[:,0]-t0>=c.start)&(d[:,0]-t0<c.start+duration)]
    subset=(t>=c.start)&(t<c.start+duration)
    dt=track[:,26]
    dp=track[track[:,27]>0,27]
    def special(angles):
        arc=(np.interp(angles,r._u_table,r._arc_table)-r._start_arc)%42
        inst=(np.arange(c.laps)[:,None]*c.lap_time+arc/c.speed).ravel()
        inst=np.sort(inst[inst<=s[-1]])
        diff=interp(inst+c.start,t,ned)-np.array([c.sample(float(k)).position for k in inst]).reshape(-1,3)
        return np.linalg.norm(diff[:,:2],axis=1)
    crossings=special([np.pi/2,3*np.pi/2])
    tips=special([0,np.pi])
    p=a['pos']
    est=interp(times,p[:,0]-t0,p[:,2:5])-info['orig']
    lag=None
    if count:
        n=round(c.lap_time*100)
        if np.isclose(n,c.lap_time*100):
            scores=[rms(np.linalg.norm(truth[:n*count,:2]-np.roll(path[:n*count,:2],i,axis=0),axis=1))
                    for i in range(-100,101)]
            lag=dict(seconds=(int(np.argmin(scores))-100)*.01,shifted_rmse_m=min(scores))
    ulog=folder/'flight.ulg'
    at=[]
    in_track=None
    if ulog.exists():
        v=ULog(str(ulog),['vehicle_status']).get_dataset('vehicle_status').data
        armed=v['arming_state']==2
        elapsed=(v['timestamp'].astype(float)-v['timestamp'][np.argmax(armed)])*1.e-6
        at=elapsed[(v['failsafe']>0)&armed][:1].tolist()
        in_track=bool(np.any(v['failsafe'][(elapsed>=c.start)&(elapsed<c.start+duration)]))
    result=dict(run=folder.name,outcome=str(a['result']),speed_mps=c.speed,laps=count,
        track_duration_s=duration,lap_time_s=c.lap_time,heading_fixed=c.fixed,
        inner_hz=1/dt.mean(),outer_hz=1/dp.mean(),max_inner_interval_ms=1000*dt.max(),
        truth_hz=(subset.sum()-1)/np.ptp(t[subset]),
        max_truth_interval_s=float(np.max(np.diff(t[subset]))),
        real_time_factor=np.ptp(q[subset,1])/np.ptp(t[subset]),
        reference_hz=float((np.diff(a['issued'][:,0])[((a['issued'][:-1,1]>=c.start)&(a['issued'][:-1,1]<c.start+duration))]).mean()**-1),
        position_rmse_m=rms(np.linalg.norm(err,axis=1)),horizontal_rmse_m=rms(e),
        horizontal_mean_m=float(e.mean()),horizontal_max_m=float(e.max()),horizontal_p95_m=float(np.percentile(e,95)),
        path_distance_rmse_m=rms(distance),path_distance_max_m=float(distance.max()),
        vertical_rmse_m=rms(err[:,2]),height_min_m=-truth[:,2].max(),height_max_m=-truth[:,2].min(),
        crossing_horizontal_m=crossings.tolist(),tip_horizontal_m=tips.tolist(),
        peak_tilt_deg=float(tilt[subset].max()),motor_saturation_pct=track[:,13].mean()*100,
        flap_saturation_pct=track[:,14].mean()*100,peak_ref_acceleration_mps2=3*c.speed**2/r.scale,
        debug_horizontal_rmse_m=rms(np.linalg.norm(track[:,23:25],axis=1)),
        estimator_horizontal_discrepancy_rmse_m=rms(np.linalg.norm((est-truth)[:,:2],axis=1)),
        failsafe_during_track=in_track,first_failsafe_after_arming_s=at[0] if at else None,
        offboard_throughout_track=bool(np.all(a['mode'][(a['mode'][:,0]-t0>=c.start)&(a['mode'][:,0]-t0<c.start+duration),2:5]==[1,1,0])),
        lag_fit=lag,
        per_lap_rmse_m=[rms(e[(s>=i*c.lap_time)&(s<(i+1)*c.lap_time)]) for i in range(count)])
    (folder/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    np.savetxt(folder/'track.csv',np.column_stack([s,path[:,:2],-path[:,2],truth[:,:2],-truth[:,2],e,distance, -err[:,2],np.interp(times,t,tilt)]),
        header='t_s,ref_n_m,ref_e_m,ref_h_m,n_m,e_m,h_m,xy_error_m,distance_to_curve_m,height_error_m,tilt_deg',delimiter=',',comments='',fmt='%.6f')
    print(folder,{k:round(v,4) if isinstance(v,float) else v for k,v in result.items() if not isinstance(v,list)})
    print('Cross/tips/individual lap RMS',crossings.round(2),tips.round(2),np.round(result['per_lap_rmse_m'],2))
if __name__=='__main__':
    for arg in sys.argv[1:]:evaluate(arg)
