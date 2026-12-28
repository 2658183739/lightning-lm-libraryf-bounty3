"""Offline and live LibraryF figures. Read-only native maps, same scales and fixed raw frame IDs."""
import json,os,sys,csv
from pathlib import Path
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.colors import LinearSegmentedColormap
root=Path(os.environ.get('V160_TOOLS',Path(__file__).resolve().parent.parent/'v160'))
out=Path(sys.argv[5]) if __name__=='__main__' else Path.cwd();out.mkdir(exist_ok=True)
font=os.environ.get('FIG_FONT','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if Path(font).is_file():
    fm.fontManager.addfont(font);mpl.rcParams['font.family']=fm.FontProperties(fname=font).get_name()
else:mpl.rcParams['font.family']=['Noto Sans CJK SC','DejaVu Sans']
mpl.rcParams.update({'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
    'axes.edgecolor':'#afbfcb','axes.titlelocation':'left','axes.titlepad':10,'axes.labelcolor':'#42586b',
    'text.color':'#102f42','xtick.color':'#42586b','ytick.color':'#42586b','axes.titlesize':14,'font.size':11})
blue='#006b8b'; rust='#c75626';teal='#0b8278';muted='#496479'
cmap=LinearSegmentedColormap.from_list('points',['#ffffff','#d9edf2','#87c5ce','#177385','#0a354b','#0b1f33'])
def start(fig,title,note):
    fig.text(.055,.936,title,fontsize=21,fontweight='bold')
    fig.text(.055,.877,note,fontsize=11.6,color=muted)
def save(fig,name,note):
    fig.text(.055,.031,note,fontsize=10,color=muted)
    fig.savefig(out/(name+'.png'),dpi=180,facecolor='white')
    plt.close(fig)
def geometry(db,stock,live=False):
    sys.path.insert(0,str(root/'geo'))
    from evaluate_fixed_libraryf_regions import Bag,Trajectory
    from pcd_io import read_pcd_xyz
    suffix='-live' if live else ''
    geo=json.loads((Path(sys.argv[4])).read_text())['runs']
    ids=['baseline','Online' if live else 'Offline']
    labels=['原版  9eb9f93 · 离线','v1.73.0-rc1 · '+('1× 在线' if live else '离线')]
    paths=[stock,Path(sys.argv[3])]
    clouds=[read_pcd_xyz(p/'map/global.pcd') for p in paths]
    fig,axes=plt.subplots(1,2,figsize=(13,7.8))
    fig.subplots_adjust(left=.069,right=.978,bottom=.206,top=.795,wspace=.175)
    start(fig,'主图书馆  |  四面墙的夹角和边长','M20 LibraryF   /   原生 global.pcd 俯视，两个视图使用相同坐标和密度色标。颜色越深，该网格点数越多。')
    for ax,cloud,key,name in zip(axes,clouds,ids,labels):
        r=geo[key]['native']
        x,y,z=cloud.T
        H,X,Y=np.histogram2d(x,y,bins=750,range=[[-20,120],[-235,-95]])
        ax.imshow(np.log1p(H.T),origin='lower',extent=[-20,120,-235,-95],vmin=0,vmax=np.log1p(18),cmap=cmap,interpolation='nearest',aspect='equal')
        ax.set_title(name,color=blue if key!='baseline' else muted)
        ax.set(xlabel='X (m)',ylabel='Y (m)')
        label='最大角偏差 %.2f°     最长边 / 最短边 %.4f'%(r['max_angle_deviation_deg'],r['longest_over_shortest_side'])
        ax.text(.5,-.201,label,transform=ax.transAxes,ha='center',fontsize=11.5)
    save(fig,'01-library'+suffix,'范围 140 × 140 m，全部高度。角偏差取 4 组相邻墙及 2 组对墙中的最大值。两侧均未对点云做对齐、仿射缩放或局部修形。')
    fig,axes=plt.subplots(2,2,figsize=(14,9),gridspec_kw={'height_ratios':[.89,1.2]})
    fig.subplots_adjust(left=.066,right=.968,bottom=.135,top=.78,wspace=.17,hspace=.60)
    start(fig,'上方弯道  |  同一位置的两次经过','上排为原生存图剖面，下排为相同的两帧原始雷达投影。固定 Y ∈ [-3, 5] m，两列的视角和轴范围一致。')
    bag=Bag(db);lookup={int(k):i for i,k in enumerate(bag.ids)}
    plan=json.loads((root/'geo/fixed-regions.json').read_text())['fixed_scan_pairs']['upper_curve']
    pair=plan[0]; assert pair==[3233,195265]
    for j,(p,cloud,key,label) in enumerate(zip(paths,clouds,ids,labels)):
        ax,ax2=axes[:,j]
        x,y,z=cloud.T;sel=(y>=-3)&(y<=5)
        H,X,Y=np.histogram2d(x[sel],z[sel],bins=(740,225),range=[[-6,16],[-2.5,.7]])
        ax.imshow(np.log1p(H.T),origin='lower',extent=[-6,16,-2.5,.7],vmin=0,vmax=np.log1p(9),cmap=cmap,interpolation='nearest',aspect='auto')
        ax.set_title(label+'   /   原生点云',color=muted if j==0 else blue)
        tr=Trajectory(p)
        for val,c,n in zip(pair,[blue,rust],['首次','回访']):
            k=lookup[val];x,y,z=tr.world(bag.time[k],bag.points(k)).T
            sel=(y>=-3)&(y<=5)
            ax2.scatter(x[sel],z[sel],color=c,s=2.4,alpha=.55,linewidths=0,label=n+'  '+str(val))
        for a in (ax,ax2):a.set(xlim=(-6,16),ylim=(-2.5,.7),xlabel='X (m)',ylabel='Z (m)');a.grid(alpha=.15)
        ax2.legend(loc='lower right',markerscale=4,frameon=True,ncol=2)
        h=geo[key]['height']
        ax2.set_title('全弯道有效网格高度差 P90  %.2f cm   ·   %d 格'%(100*h['pooled_p90_m'],h['cells_used_for_p90']),fontsize=13)
    save(fig,'02-bend'+suffix,'下排选取预先固定清单第 1 对，用各自存图位姿投影。标题统计覆盖固定清单全部有效对。Z 轴相对 X 轴放大显示，两列相同。')
    fig,ax=plt.subplots(figsize=(13,6.4))
    fig.subplots_adjust(left=.075,right=.962,bottom=.19,top=.77)
    start(fig,'弯道逐对核对  |  局部残差仍然存在','15 对固定雷达帧，单对至少有 20 个可比平坦网格才参与统计。空缺表示证据不足。')
    ix=np.arange(1,len(plan)+1)
    for idx,(key,label,c) in enumerate(zip(ids,labels,[muted,teal])):
        h=geo[key]['height']
        assert [r['bag_row_ids'] for r in h['pairs']]==plan
        vals=[100*r['p90_m'] if r['p90_m'] is not None else np.nan for r in h['pairs']]
        ax.bar(ix-.185+idx*.37,vals,.36,color=c,label=label)
        if idx:
            for i,v in zip(ix,vals):
                if np.isfinite(v):ax.text(i+.19,v+2.5,'%.1f'%v,ha='center',color=rust if v>10 else teal,fontsize=9)
                else:ax.text(i,18,'缺',color=muted,ha='center')
    ax.axhline(10,color=rust,lw=1.3,ls='--',label='内部参考线 10 cm')
    ax.set(xticks=ix,xlim=(.25,15.75),ylabel='每对网格高度差 P90 (cm)',xlabel='固定清单中的序号')
    ax.legend(frameon=False,ncol=3,loc='upper right',bbox_to_anchor=(1,1.14))
    ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    save(fig,'03-bend-pairs'+suffix,'网格边长 0.5 m，单帧每格至少 3 点，剔除格内高度分散的单元。两版有效网格数可能不同。参考线仅用于自查，官方未指定此线。')
if __name__=='__main__':
    geometry(Path(sys.argv[1]),Path(sys.argv[2]),'--live' in sys.argv)
