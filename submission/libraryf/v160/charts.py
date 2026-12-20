"""Static figures from raw results and native maps. Run in the evidence directory."""
import csv,json,sys
from pathlib import Path
import numpy as np
from matplotlib.lines import Line2D
from views import plt,start,save,blue,rust,teal,muted
OUT=Path(__file__).resolve().parent/'results'
from geo.pcd_io import read_pcd_xyz

def rows(name):
    with (OUT/(name+'.csv')).open() as f:return list(csv.DictReader(f))

def shifts():
    fig,axes=plt.subplots(1,3,figsize=(15.2,9))
    fig.subplots_adjust(left=.095,right=.97,top=.78,bottom=.10,wspace=.18)
    start(fig,'改变丢包位置后，哪些结果发生了变化？','M20 户外录包  ·  22 组混合中断  /  底色标记源码冻结后增加的 6 组  /  每组与本版完整输入比较')
    tr=rows('shift-trajectory')
    maps=rows('shift-map')
    keys=[r['test'] for r in tr if r['version']=='W3' and r['channel']=='raw']
    assert len(keys)==22
    y=np.arange(len(keys))
    for i,ax in enumerate(axes):
        tag=['raw','saved',None][i]
        data=[r for r in tr if r['channel']==tag] if i<2 else [r for r in maps if float(r['leaf_m'])==.25]
        lookup={(r['test'],r['version']):float(r['peak_m'] if i<2 else r['jaccard'])*[1,1,100][i] for r in data}
        a,b=[np.array([lookup[k,v] for k in keys]) for v in ['W3','RC1']]
        ax.set_title(['原始前端最大偏差  /  m   ↓','存图轨迹最大偏差  /  m   ↓','25 cm 体素 IoU  /  %   ↑'][i],fontsize=13)
        ax.set_ylim(21.6,-.7);ax.set_yticks(y,keys if i==0 else ['']*len(keys))
        ax.tick_params(axis='y',length=0,pad=10)
        ax.axhspan(15.5,21.6,color='#edf6f7',zorder=0)
        ax.grid(axis='x',color='#dce5eb',alpha=.85)
        ax.set_xlim(0,[33,9,35][i])
        ax.set_xticks([np.arange(0,33,5),np.arange(0,9,2),np.arange(0,36,5)][i])
        for j,(m,n) in enumerate(zip(a,b)):
            if abs(m-n)<1e-7:
                ax.scatter(n,j,color='#8a9fad',s=25,zorder=3)
            else:
                color=blue if (m-n)*[1,1,-1][i]>0 else rust
                ax.plot([m,n],[j,j],color=color,lw=1.9)
                ax.scatter(m,j,s=48,facecolor='white',edgecolor=muted,lw=1.45,zorder=4)
                ax.scatter(n,j,s=43,facecolor=color,zorder=5)
    fig.legend([Line2D([],[],linestyle='',marker='o',markersize=7,markeredgewidth=1.5,
                       markeredgecolor=c,markerfacecolor=f) for c,f in [(muted,'white'),(blue,blue),(rust,rust),('#8a9fad','#8a9fad')]],
               ['W3','RC1 改善','RC1 退步','两版相同'],loc='upper right',frameon=False,bbox_to_anchor=(.977,.909),ncol=4,columnspacing=1,handletextpad=.2)
    save(fig,'04-outages','轨迹按共有时间比较，超过 1 秒的空档不插值。点云直接取原坐标，不做 ICP 对齐。结果反映丢包敏感性，未使用外部真值。')

def soak():
    summary=json.loads((OUT/'hour-summary.json').read_text())
    c=rows('hour-cycles')
    t,rss,hwm,*_=np.loadtxt(OUT/'hour-samples.csv',skiprows=1,delimiter=',').T
    fig,(a,b)=plt.subplots(2,1,figsize=(13,7.6),gridspec_kw={'height_ratios':[1.9,1]})
    fig.subplots_adjust(left=.09,bottom=.14,top=.80,right=.96,hspace=.43)
    start(fig,'单进程连续建图一小时，内存有没有持续增长？',
          f"单核离线  ·  {summary['cycles']} 轮  /  同一进程反复建图、存图、释放  /  {summary['samples']:,} 次采样  /  进程高水位 {summary['hwm_mib']:.1f} MiB")
    a.plot(t/60,rss/1024,color=blue,lw=.75,label='采样 RSS')
    a.plot(t/60,hwm/1024,color=rust,lw=1.65,label='历史峰值 VmHWM')
    a.set_ylabel('内存  /  MiB');a.set_ylim(0,summary["hwm_mib"]*1.2)
    a.legend(frameon=False,loc='lower right',ncol=2,facecolor='white',framealpha=.95)
    a.text(.013,.9,f"前 10 轮 RSS P95   {summary['rss_p95_first_mib']:.1f} MiB      末 10 轮   {summary['rss_p95_last_mib']:.1f} MiB",transform=a.transAxes,color=muted)
    b.plot([float(r['end_s'])/60 for r in c],[float(r['duration_s']) for r in c],marker='.',color=teal,lw=1.3)
    b.set_ylabel('单轮耗时  /  秒')
    for ax in (a,b):
        ax.set_xlim(0,max(t)/60+.25);ax.set_xticks(range(0,61,5))
        ax.grid(axis='y',color='#dce5eb');ax.set_xlabel('进程运行时间  /  分钟')
    save(fig,'05-hour','每轮输入 M20 完整录包，每轮重建会话。未测试连续一小时在线订阅、单张地图持续增长或 ARM64 温度与限频。')

def field():
    with Path('ws.csv').open() as f: data=list(csv.DictReader(f))
    cases=['offline-4','online-4','online-1','drop2-4','drop6-4']
    assert len(data)==len(cases)
    refs={}
    for k in cases:
        p=Path('ws')/k
        refs[k]=read_pcd_xyz(p/'map/global.pcd').T
    x0,x1,y0,y1=min(a[0].min() for a in refs.values()),max(a[0].max() for a in refs.values()),min(a[1].min() for a in refs.values()),max(a[1].max() for a in refs.values())
    print('XY extents',x0,x1,y0,y1)
    fig,axes=plt.subplots(2,3,figsize=(15,9))
    fig.subplots_adjust(left=.07,right=.97,top=.785,bottom=.11,wspace=.19,hspace=.45)
    start(fig,'M20 户外闭环  ·  五项回放的原始地图','v1.60.0-rc1  /  global.pcd 顶视图  /  同一坐标范围，未配准、修补或裁切  /  首尾指标来自 places.bin')
    from views import cmap
    x,y= np.linspace(x0-1,x1+1,880), np.linspace(y0-1,y1+1,round(880*(y1-y0+2)/(x1-x0+2)))
    for i,k in enumerate(cases):
        ax=axes.flat[i]
        r=next(r for r in data if r["run"]==k)
        xyz=refs[k]
        H=np.histogram2d(xyz[0],xyz[1],bins=[x,y])[0]
        assert H.sum()==xyz.shape[1]
        ax.imshow(np.log1p(H.T),origin='lower',cmap=cmap,extent=[x[0],x[-1],y[0],y[-1]],vmin=0,vmax=np.log(8),interpolation='bilinear')
        ax.set_title(k+'   ·   '+format(xyz.shape[1],',')+' 点',fontsize=12)
        ax.set_xlabel(f"首尾 {float(r['gap_m']):.3f} m     Δz {float(r['saved_dz_m']):+.3f} m",labelpad=2)
        ax.tick_params(labelsize=9)
    ax=axes.flat[-1];ax.axis('off')
    ax.text(.03,.88,'图中横纵轴为原坐标 X、Y（米）',fontsize=13,color=blue)
    ax.text(.03,.13,'颜色深浅表示投影点密度。\n\n完整输入覆盖率和中断敏感性\n需同时检查轨迹和传感器计数。\n\n录包缺少外部真值，首尾接近\n不能证明沿途精度。',fontsize=11.7,color=muted,linespacing=1.4)
    save(fig,'06-field','按 M20 指南第 3 节在 x86-64 工作站串行回放，各 1 次。在线使用原速。drop2、drop6 是人为中断，未改变保留消息的时间戳。')

if __name__=='__main__':
    for mode in sys.argv[1:] or ['shifts','soak','field']:dict(shifts=shifts,soak=soak,field=field)[mode]()
