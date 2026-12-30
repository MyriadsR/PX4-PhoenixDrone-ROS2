"""Evaluate local runs using logged Gazebo truth, PX4 ULog and actual ADRC ticks."""
import json
from pathlib import Path

import numpy as np
from pyulog import ULog

HERE = Path(__file__).resolve().parent


def rms(x):
    return float(np.sqrt(np.mean(x**2)))


def hz(t):
    return float((len(t)-1)/(t[-1]-t[0]))


def duplicates(stamps):
    return float(100*np.mean(np.diff(stamps)==0))


def assess(folder):
    info = json.loads((folder/'run.json').read_text())
    legacy = info['airframe'] == 'legacy'
    data = np.load(folder/'samples.npz')
    d, q = data['debug'], data['pose']
    log = ULog(str(folder/'flight.ulg'), ['vehicle_status'])
    mode = log.get_dataset('vehicle_status').data
    armed = mode['arming_state'] == 2
    par = log.initial_parameters
    assert par['SYS_AUTOSTART'] == 4023
    for k,v in info['live_parameters'].items():
        assert abs(par[k]-v) < .0001, (folder,k)
    baro = info['profile'] == 'baro'
    assert par['EKF2_HGT_REF'] == (0 if baro else 1)
    assert np.isclose(par['EKF2_BARO_NOISE'], .1 if baro else 3.5)
    assert info['curve'] == ('early_lift' if baro else 'quintic')
    row = dict(airframe=info['airframe'], target_inner_hz=info['inner_hz'], profile=info['profile'], seed=info['seed'],
               result=str(data['result']), ulg_dropouts=len(log.dropouts),
               failsafe_while_armed=bool(mode['failsafe'][armed].any()),
               offboard_while_armed=bool(armed.any() and (mode['nav_state'][armed]==14).all()))
    if not len(d):
        return row, None
    t0 = d[0,0]
    t = q[:,0] - t0
    for topic in ('omega','att','pos','pose'):
        a = data[topic]
        a = a[a[:,0]>=t0]
        i = np.argmax(np.diff(a[:,0]))
        row[topic+'_max_arrival_gap_ms'] = float((a[i+1,0]-a[i,0])*1e3)
        if topic == 'pose':
            row['simulated_ms_at_largest_pose_gap'] = float((a[i+1,1]-a[i,1])*1e3)
    row['elapsed_s'] = float(d[-1,0]-t0)
    duration = round(row['elapsed_s'])
    capture = d[d[:,0]<t0+duration] if row['result']=='complete' else d
    row['timesync_resets'] = (folder/'launch.log').read_text(errors='replace').count(
        'time jump detected. Resetting time synchroniser')
    ids = d[:,30] if d.shape[1] >= 35 else data['motors'][:,2]
    changes = np.flatnonzero(np.r_[True, np.diff(ids)!=0, True])
    row['maximum_consecutive_reuses_gyro'] = int(np.diff(changes).max()-1)
    if d.shape[1] >= 35:
        # Do not use the two machines' sample and wall clock timestamps to compute ages.
        for label,column in (('att_receipt_age',31),('gyro_receipt_age',32),
                             ('pos_receipt_age',33),('control_compute_to_publish',34)):
            values = capture[:,column]
            if label=='pos_receipt_age':
                values = values[capture[:,27]>0]
            row[label+'_ms_p50_p95_p99_max'] = np.percentile(values*1e3,[50,95,99,100]).tolist()
        row['compute_exceeded_period_count'] = int(np.sum(capture[:,34] > 1./info['inner_hz']))
    if row['result'] != 'complete':
        row['stop_reason'] = [line.split('ADRC output stopped')[-1].strip()
                for line in (folder/'launch.log').read_text(errors='replace').splitlines()
                if 'ADRC output stopped' in line]
        return row, None
    assert duration >= 30 and t[-1] >= duration
    row['duration_s'] = duration
    def active(a):
        return a[(a[:,0] >= t0) & (a[:,0]<t0+duration)]
    assert not row['failsafe_while_armed'] and row['offboard_while_armed'], folder
    flags = active(data['mode'])[:,2:5]
    assert len(flags) and np.all(flags==[1,1,0]), folder
    pre = (t>=-.5)&(t<0)
    climb = (t>=0)&(t<5)
    hold = (t>=5)&(t<duration)
    assert pre.any() and hold.any()
    w,x,y,z = q[:,5:9].T
    body_z = np.column_stack((2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))
    tilt = np.degrees(np.arccos(np.clip(body_z[:,2],-1.,1.)))
    xyz = q[:,2:5] - q[pre,2:5].mean(0)
    imu = xyz + (.357 if legacy else .2439581)*(body_z-body_z[pre].mean(0))
    xy = np.linalg.norm(imu[:,:2],axis=1)
    rx,ry = 2*(x*z-w*y),2*(y*z+w*x)
    if legacy:
        clear = q[:,4]+.17*body_z[:,2]-.100*np.abs(rx)-.300*np.abs(ry)
    else:
        clear = q[:,4]+np.minimum(-.08535515*rx,.1020588*rx)-.005*np.abs(ry)
    assert np.min(clear[hold])>.002
    ticks = active(d)
    outer = ticks[ticks[:,27]>0]
    motor = data['motors']
    motor = motor[(motor[:,0]>=t0-.001) & (motor[:,0]<t0+duration)]
    for topic in ('motors','servos','att','omega','pos','esc','s0','s1'):
        a = active(data[topic])
        row[topic+'_observed_hz'] = hz(a[:,0])
    row.update(inner_hz=float(1/np.mean(ticks[1:,26])), outer_hz=float(1/np.mean(outer[1:,27])),
               inner_messages=len(ticks),outer_messages=len(outer),
               interval_ms_p50_p95_p99_max=np.percentile(ticks[1:,26]*1e3,[50,95,99,100]).tolist(),
               outer_ms_p50_p95_p99_max=np.percentile(outer[1:,27]*1e3,[50,95,99,100]).tolist(),
               repeat_gyro_pct=duplicates(ticks[:,30] if ticks.shape[1] >= 35 else motor[:,2]), repeat_att_pct=duplicates(ticks[:,28]),
               repeat_position_pct=duplicates(outer[:,29]),
               motor_sat_pct=float(100*ticks[:,13].mean()), flap_sat_pct=float(100*ticks[:,14].mean()),
               max_motor_cmd_rad_s=float(np.max(motor[:,3:5])*(2500 if legacy else 1885)),
               max_abs_flap_rad=float(np.max(np.abs(ticks[:,21:23]))),
               preflight_tilt_deg=float(np.max(tilt[pre])),
               liftoff_s=float(t[climb&(clear>.002)][0]), peak_tilt_deg=float(tilt[climb].max()),
               peak_imu_drift_cm=float(100*xy[climb].max()), hover_tilt_mean_deg=float(tilt[hold].mean()),
               hover_min_clearance_m=float(clear[hold].min()),
               hover_imu_z_rmse_cm=100*rms(imu[hold,2]-1), hover_imu_xy_rms_cm=100*rms(xy[hold]),
               hover_imu_z_mean_m=float(imu[hold,2].mean()),
               hover_imu_z_final_m=float(np.interp(duration,t,imu[:,2])),
               hover_imu_z_max_abs_error_cm=float(100*np.abs(imu[hold,2]-1).max()),
               hover_origin_xy_rms_cm=100*rms(np.linalg.norm(xyz[hold,:2],axis=1)),
               hover_origin_z_rmse_cm=100*rms(xyz[hold,2]-1),
               simulated_s=float(np.interp(duration,t,q[:,1])-np.interp(0,t,q[:,1])))
    # Compare bridge outputs against the nearby normalized commands, allowing
    # for callback ordering and transport. This is a scale check, not latency.
    servo = data['servos']
    speed = info['live_parameters']['SIM_GZ_EC_MAX1']
    limit = np.radians(info['live_parameters']['SIM_GZ_SV_MINA1'])
    for topic,commands,scaled,bound in (
            ('esc',motor,motor[:,3:5]*speed,.51),
            ('s0',servo,-servo[:,3:4]*limit,.0011*limit),
            ('s1',servo,-servo[:,4:5]*limit,.0011*limit)):
        bridge = active(data[topic])
        bridge = bridge[(bridge[:,0]>t0+.05)&(bridge[:,0]<t0+duration-.05)]
        index = np.searchsorted(commands[:,0],bridge[:,0])[:,None]+np.arange(-5,2)
        index = np.clip(index,0,len(commands)-1)
        errors = np.abs(scaled[index]-bridge[:,None,1:]).max(axis=2).min(axis=1)
        row[topic+'_bridge_p99_error'] = float(np.percentile(errors,99))
        assert row[topic+'_bridge_p99_error'] <= bound, (folder,topic)
    assert abs(row['inner_hz']-info['inner_hz'])<2 and abs(row['outer_hz']-info['outer_hz'])<1
    assert np.isfinite(ticks).all() and np.isfinite(q).all()
    return row, (t,tilt,xy*100,(imu[:,2]-1)*100,ticks[:,0]-t0,ticks[:,26]*1000)


def grouping(rows, airframe, profile, duration, rate):
    return {r['seed']:name for name,r in rows.items() if r['result']=='complete' and
            r['airframe']==airframe and r['profile']==profile and r['duration_s']==duration and r['target_inner_hz']==rate}


def main():
    rows, series = {}, {}
    for record in sorted(HERE.glob('*/samples.npz')):
        folder = record.parent
        if not (folder/'flight.ulg').exists():
            continue
        rows[folder.name],series[folder.name] = assess(folder)
    new = grouping(rows,'tailsitter','baro',30,400)
    slow = grouping(rows,'tailsitter','baro',30,200)
    old = grouping(rows,'legacy','baro',30,200)
    keys = ('inner_hz','outer_hz','att_observed_hz','omega_observed_hz','pos_observed_hz',
            'repeat_gyro_pct','repeat_att_pct','repeat_position_pct','esc_observed_hz',
            's0_observed_hz','s1_observed_hz','liftoff_s','peak_tilt_deg','peak_imu_drift_cm',
            'hover_imu_z_rmse_cm','hover_imu_xy_rms_cm','hover_imu_z_mean_m',
            'hover_tilt_mean_deg','motor_sat_pct','flap_sat_pct')
    result = dict(runs=rows)
    for name,groups in [('tailsitter',new),('legacy',old),('inner200',slow)]:
        if not groups: continue
        result[name] = dict(seeds=sorted(groups),mean={k:float(np.mean([rows[n][k] for n in groups.values()])) for k in keys})
    result['paired_initial_parameters'] = {}
    for seed in sorted(set(new) & set(old) & set(slow)):
        new_params, old_params, slow_params = [
            ULog(str(HERE/g[seed]/'flight.ulg'),['vehicle_status']).initial_parameters
            for g in (new,old,slow)]
        assert new_params == slow_params
        diff = sorted(k for k in new_params if new_params[k] != old_params[k])
        result['paired_initial_parameters'][seed] = dict(total=len(new_params),
                tailsitter_400_vs_tailsitter_200=[], tailsitter_400_vs_legacy=diff)
    (HERE/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    for name,r in rows.items():
        if r['result'] != 'complete':
            print(name, r['result'],r.get('elapsed_s'),r.get('stop_reason'))
            continue
        print(name,r['result'],*(f"{r.get(k,0):.3f}" for k in ('inner_hz','outer_hz','repeat_gyro_pct','liftoff_s','peak_tilt_deg','hover_imu_z_rmse_cm','hover_imu_xy_rms_cm')))
    if set(new)==set(old) and len(new)>=3:
        plot(rows,series,new,old,slow)
    if 'baro_06_timing' in rows and rows['baro_06_timing']['result']=='complete':
        timing_plot(series['baro_06_timing'])


def plot(rows, series, new, old, slow):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    plt.rcParams.update({'font.family':'Noto Sans CJK JP', 'font.size':10.5,
                         'axes.unicode_minus':False, 'axes.spines.top':False,
                         'axes.spines.right':False, 'axes.edgecolor':'#c6d2df',
                         'xtick.color':'#455b70', 'ytick.color':'#455b70',
                         'axes.labelcolor':'#455b70','text.color':'#172e47'})
    teal,amber,gray = '#007c80','#bd591d','#697999'
    scenarios=[(old,'原机体  ·  原增益  ·  200 Hz',gray,'-')]
    if set(slow)==set(new):
        scenarios += [(slow,'新机体  ·  新增益  ·  200 Hz',amber,(0,(4,2)))]
    scenarios += [(new,'新机体  ·  新增益  ·  400 Hz',teal,'-')]
    figure,axes=plt.subplots(2,2,figsize=(12.8,8.1))
    figure.subplots_adjust(left=.068,right=.973,top=.776,bottom=.125,hspace=.55,wspace=.145)
    figure.text(.066,.935,'尾座无人机 ADRC 起飞与悬停对照',fontsize=20,weight='bold')
    figure.text(.067,.886,'Gazebo  ·  1 m 起飞  /  5 s 上升  /  外环 100 Hz  /  气压计定高  　　每条曲线为 3 个相同种子下的逐时刻均值',
                fontsize=11,color='#43596e')
    figure.legend(handles=[Line2D([],[],color=c,lw=2.4,ls=ls,label=l)
                           for _,l,c,ls in scenarios],ncol=3,frameon=False,
                  loc='center left',bbox_to_anchor=(.057,.838),columnspacing=3.7,handlelength=3.2)
    panels=[('起飞倾角（°）',1,'peak_tilt_deg','平均峰值'),
            ('起飞水平偏移（cm）',2,'peak_imu_drift_cm','平均峰值'),
            ('悬停高度误差（cm）',3,'hover_imu_z_rmse_cm','平均 RMSE'),
            ('悬停水平偏移（cm）',2,'hover_imu_xy_rms_cm','平均 RMS')]
    for i,(ax,(title,col,metric,label)) in enumerate(zip(axes.flat,panels)):
        grid = np.linspace(0,5,401) if i<2 else np.linspace(5,30,1301)
        ax.set_xlim(grid[0],grid[-1])
        ax.set_title(title,loc='left',pad=12,fontsize=12.5,weight='bold')
        ax.set_xlabel('接管后时间（s）',fontsize=10)
        ax.grid(axis='y',color='#dae2ec',lw=.65)
        if col==3:
            ax.axhline(0,color='#a0afbb',lw=.8)
        ax.text(.535,1.07,label,transform=ax.transAxes,color='#51677c',fontsize=9.5)
        for j,(group,_,color,ls) in enumerate(scenarios):
            arr=np.array([np.interp(grid, series[n][0], series[n][col]) for n in group.values()])
            mean=np.mean([rows[n][metric] for n in group.values()])
            ax.text(.752+j*.116,1.07,f'{mean:.2f}',transform=ax.transAxes,color=color,
                    ha='center',fontsize=10.5,weight='bold')
            ax.plot(grid,arr.mean(0),color=color,ls=ls,lw=1.75 if j==len(scenarios)-1 else 1.35)
        if col!=3:ax.set_ylim(bottom=0)
    figure.text(.067,.032,'偏移取 Gazebo 真值中 IMU 安装点相对接管前的位置。图上方各项先逐轮计算，再取均值。中断试次和长时间悬停试次另列。',
                fontsize=10,color='#455b70')
    figure.savefig(HERE/'comparison.png',dpi=155)
    plt.close(figure)


def timing_plot(truth):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d = np.load(HERE/'baro_06_timing/samples.npz')['debug']
    t = d[:,0]-d[0,0]
    d,t = d[t<120],t[t<120]
    period = d[:,26]*1000
    outer = d[:,27]>0
    cost = d[:,34]*1000
    overruns = cost>2.5
    sec = np.arange(120)
    sample = t.astype(int)
    def per_second(values, percentile):
        return np.array([np.percentile(values[sample==s],percentile) for s in sec])
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'axes.spines.top':False,'axes.spines.right':False,
                         'axes.edgecolor':'#c6d2df','xtick.color':'#455b70','ytick.color':'#455b70',
                         'text.color':'#172e47','font.size':10.4})
    teal,gray,orange='#007c80','#637997','#bf511b'
    fig,axs=plt.subplots(3,1,figsize=(11.2,8.2),sharex=True)
    fig.subplots_adjust(left=.075,right=.953,bottom=.118,top=.803,hspace=.65)
    fig.text(.073,.93,'ADRC 外环 100 Hz、内环 400 Hz 的连续运行记录',fontsize=18,weight='bold')
    fig.text(.074,.877,f'Gazebo  ·  接管后 120 秒  ·  内环 {len(t):,} 拍  /  外环 {outer.sum():,} 拍  ·  反馈来自 PX4 SITL',fontsize=11,color='#455b70')
    for ax in axs:
        ax.set_xlim(0,120)
        ax.set_xticks(np.arange(0,121,10))
        ax.grid(axis='y',color='#dae2ec',lw=.6)
    ax = axs[0]
    ax.set_title('相对起点的高度（m）',loc='left',fontsize=12,weight='bold')
    hold = (truth[0]>=0)&(truth[0]<=120)
    ax.axhline(1,ls='--',color=gray,lw=1.2,label='目标 1 m')
    ax.plot(truth[0][hold],1+truth[3][hold]/100,color=teal,lw=1.5,label='Gazebo 真值')
    ax.set_ylim(-.02,1.2)
    ax.legend(loc='lower right',frameon=False,ncol=2)
    ax = axs[1]
    ax.set_title('控制回调到指令发布的耗时（ms）',loc='left',fontsize=12,weight='bold')
    ax.axhline(2.5,ls='--',color=orange,lw=1.,label='内环周期 2.5 ms')
    ax.plot(sec+.5,per_second(cost,50),color=gray,lw=1.4,label='每秒中位数')
    ax.plot(sec+.5,per_second(cost,99),color=teal,lw=1.5,label='每秒 99 分位')
    ax.scatter(t[overruns],cost[overruns],color=orange,s=25,label=f'超过周期 {overruns.sum()} 拍')
    ax.set_ylim(0,4.0)
    ax.legend(loc='upper left',frameon=False,ncol=2,fontsize=9)
    ax=axs[2]
    ax.set_title('实际内环周期间隔（ms）',loc='left',fontsize=12,weight='bold')
    ax.fill_between(sec+.5,per_second(period,1),per_second(period,99),color=teal,alpha=.19,
                    label='每秒 1 至 99 分位')
    ax.plot(sec+.5,per_second(period,50),color=teal,lw=1.35,label='每秒中位数')
    ax.set_ylim(1.8,3.45)
    ax.legend(frameon=False,ncol=2,loc='upper right',fontsize=9)
    ax.set_xlabel('接管后时间（s）')
    fig.text(.075,.031,'控制计算耗时使用伴随端单调时钟，不含传感器上行、控制指令下行或执行器机械响应。',fontsize=10,color='#455b70')
    fig.savefig(HERE/'timing.png',dpi=145)
    plt.close(fig)


if __name__ == '__main__':
    main()
