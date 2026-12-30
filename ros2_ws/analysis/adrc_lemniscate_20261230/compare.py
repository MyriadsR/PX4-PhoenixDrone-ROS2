"""Plot all laps at equal map scale. Video uses a common 1x clock, with no lag correction."""
import numpy as np
import json, subprocess, sys
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
mpl.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'xtick.color':'#52637A','ytick.color':'#52637A','font.size':11})
ink='#152C44'
muted='#465F77'
light='#DBE4EC'
ref='#223E5C'
colors=['#0B8576','#1673C6','#DA5424']
def load(folder):
    d=Path(folder)
    data=np.loadtxt(d/'track.csv',skiprows=1,delimiter=',')
    m=json.loads((d/'summary.json').read_text())
    cfg=json.loads((d/'run.json').read_text())
    assert m['outcome']=='complete'
    data[:,[1,4]]-=cfg['center_ned'][0]
    data[:,[2,5]]-=cfg['center_ned'][1]
    return data,m

def line(fig,a,b,y):
    fig.add_artist(Line2D([a,b],[y,y],lw=1,color=light,transform=fig.transFigure))

def compare(records,movie=False):
    fig=plt.figure(figsize=(12.8,8.8),dpi=100,facecolor='white')
    text=lambda x,y,s,fs=13,co=ink,**kw:fig.text(x,y,s,fontsize=fs,color=co,va='center',**kw)
    text(.052,.945,'ADRC  |  8 字轨迹跟踪',24,weight='bold')
    text(.053,.891,'Gazebo 机体真值    /    外环 100 Hz    内环 400 Hz    /    高度 10 m    /    单圈 42 m',12,muted)
    fig.add_artist(Line2D([.718,.758],[.93,.93],lw=2,color=ref,ls='--',transform=fig.transFigure))
    text(.769,.932,'参考',12)
    fig.add_artist(Line2D([.844,.884],[.93,.93],lw=2.5,color=colors[0],transform=fig.transFigure))
    text(.894,.932,'仿真轨迹',12)
    line(fig,.052,.948,.857)
    artists=[]
    for i,(data,m) in enumerate(records):
        mid=.192+i*.308
        col=colors[i]
        n=round(m['lap_time_s']*100)
        text(mid-.11,.811,f"{m['speed_mps']:g} m/s",19,col,weight='bold')
        text(mid+.11,.810,f"{m['lap_time_s']:g} 秒 / 圈"+('' if movie else f"   ·   {m['laps']} 圈"),12,muted,ha='right')
        ax=fig.add_axes([mid-.13,.228,.26,.544])
        ax.set(xlim=(-5,5),ylim=(-9.2,9.2),xticks=[-4,-2,0,2,4],yticks=[-8,-4,0,4,8])
        ax.set_aspect('equal')
        ax.grid(color='#E2E8EF',lw=.8)
        ax.set_axisbelow(True)
        ax.tick_params(which='both',length=0,pad=6,labelsize=11)
        for spine in ax.spines.values():spine.set_color(light)
        if not i:ax.set_ylabel('北向位移  (m)',color=muted,labelpad=7)
        ax.set_xlabel('东向位移  (m)',color=muted,labelpad=3)
        ax.plot(data[:n,2],data[:n,1],color=ref,lw=1.65,dashes=(3,2.2),zorder=4)
        if not movie:
            for k in range(m['laps']):
                lap=data[k*n:(k+1)*n+1]
                ax.plot(lap[:,5],lap[:,4],lw=1.9 if k==m['laps']-1 else 1.4,
                        color=col,alpha=1 if k==m['laps']-1 else .41)
            text(mid,.12,f"水平 RMSE    {m['horizontal_rmse_m']:.2f} m",15,col,weight='bold',ha='center')
            text(mid,.081,f"高度 RMSE    {m['vertical_rmse_m']*100:.1f} cm",12,muted,ha='center')
        else:
            tail,=ax.plot([],[],lw=2.3,color=col,alpha=.94,zorder=3)
            link,=ax.plot([],[],lw=1.6,ls=':',color=ink,zorder=5)
            target,=ax.plot([],[],'o',ms=10,mfc='white',mec=ref,mew=2.2,zorder=6)
            dot,=ax.plot([],[],'o',ms=8,mfc=col,mec='white',mew=1,zorder=7)
            dist=text(mid,.12,'',15,col,weight='bold',ha='center')
            high=text(mid,.081,'',12,muted,ha='center')
            artists.append((data,n,tail,link,target,dot,dist,high))
    line(fig,.052,.948,.057)
    if not movie:
        text(.052,.028,'原点为 8 字交叉点。深色实线为末圈，浅色实线为前几圈。误差按同一时刻计算，未做时移补偿。',11,muted)
        fig.savefig('comparison.png',dpi=145,facecolor='white')
        plt.close(fig)
        return
    text(.052,.028,'空心圆为同一时刻的参考位置，实心圆为 Gazebo 真值。实线保留最近一圈的航迹。',11,muted)
    clock=text(.948,.028,'',12,ink,weight='bold',ha='right')
    w,h=fig.canvas.get_width_height()
    fig.canvas.draw()
    bg=fig.canvas.copy_from_bbox(fig.bbox)
    fps=20
    p=subprocess.Popen(['gst-launch-1.0','-qe','fdsrc','fd=0','!','rawvideoparse',
                  'format=rgba',f'width={w}',f'height={h}',f'framerate={fps}/1',
                  '!','videoconvert','!','video/x-raw,format=I420','!','x264enc',
                  'speed-preset=veryfast','threads=2','pass=qual','quantizer=16',
                  '!','h264parse','!','mp4mux','faststart=true','!','filesink','location=tracking.mp4'],stdin=subprocess.PIPE)
    duration=min(21.,min(m['track_duration_s'] for _,m in records))
    try:
        for k in range(int(duration*fps)):
            fig.canvas.restore_region(bg)
            second=k/fps
            j=round(second*100)
            for data,n,tail,link,target,dot,dist,high in artists:
                a=data[j]
                hist=data[max(j-n,0):j+1]
                tail.set_data(hist[:,5],hist[:,4])
                link.set_data(a[[2,5]],a[[1,4]])
                target.set_data([a[2]],[a[1]])
                dot.set_data([a[5]],[a[4]])
                dist.set_text(f'水平误差    {a[7]:.2f} m')
                high.set_text(f'相对高度    {a[6]:.2f} m')
                for obj in [tail,link,target,dot,dist,high]:fig.draw_artist(obj)
            clock.set_text(f'同步回放   1×     {second:05.2f} s')
            fig.draw_artist(clock)
            p.stdin.write(fig.canvas.buffer_rgba())
    finally:
        p.stdin.close()
        assert p.wait(timeout=15)==0
        plt.close(fig)

if __name__=='__main__':
    recs=[load(path) for path in sys.argv[1:] if path!='--movie']
    assert len(recs)==3
    compare(recs)
    if '--movie' in sys.argv:compare(recs,True)
