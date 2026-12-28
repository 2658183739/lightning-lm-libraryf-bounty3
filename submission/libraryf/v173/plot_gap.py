"""Plot loss130 and the exported subset of two paired outage audits."""
import csv
import os
from pathlib import Path
import sys
import matplotlib as mpl
mpl.use('Agg')
from matplotlib import font_manager as fm
import matplotlib.pyplot as plt

root = Path(sys.argv[1])
font = Path(os.environ.get('FIG_FONT', '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'))
fm.fontManager.addfont(str(font))
ink, slate, blue, red, green = '#132E43','#4A6578','#236294','#B34727','#15705F'
mpl.rcParams.update({'font.family':fm.FontProperties(fname=str(font)).get_name(),
    'axes.unicode_minus':False, 'axes.spines.top':False,'axes.spines.right':False,
    'axes.edgecolor':'#C5D5DF','axes.labelcolor':slate,'text.color':ink,
    'xtick.color':slate,'ytick.color':slate,'font.size':11})


def load(name):
    with (root / (name + '.csv')).open() as stream:
        return list(csv.DictReader(stream))


path = [r for r in load('loss130') if float(r['dt_s']) >= 0]
ts = [float(r['dt_s']) for r in path]
start = next(t for t,r in zip(ts,path) if r['write']=='1')
sel = load('accel-validation') + load('accel-writes')
exported = [r for r in sel if r['exported']=='1']
suspect, = [r for r in exported if (r['group'], r['case']) == ('sample_joint680','loss130')]
fig, (a,b) = plt.subplots(1,2,figsize=(12.5,5.4), gridspec_kw={'width_ratios':[1.3,1]})
fig.subplots_adjust(left=.070,right=.971,top=.74,bottom=.215,wspace=.245)
fig.text(.05,.9,'断流恢复后，持续的倾角差伴随高度偏差扩大',fontsize=19,weight='bold')
fig.text(.05,.835,'M20 Pro 室外闭环     /     雷达与 IMU 同时中断 6.8 秒     /     sample_joint680 · loss130',color=slate)
for ax in (a,b):
    ax.grid(axis='y',color='#DFE7EA',lw=.8)
    ax.set_axisbelow(True)
    ax.set_ylim(0,4.1)
a.set_title('恢复后相对完整回放的偏差（米）',loc='left',fontsize=12,pad=9)
a.set_xlim(0,15)
a.axvline(start,ls=':',color=slate)
a.text(start+.24,3.62,'首次写图 %.1f 秒' % start,color=slate,fontsize=10)
for col,label,color in [('dz','竖直',red),('xy','水平',blue),('rigid_residual','首帧对齐后 3D',green)]:
    ys = [abs(float(r[col])) for r in path]
    a.plot(ts,ys,lw=2.1,color=color)
    a.text(14.9,ys[-1]+.15,'%s  %.2f' % (label,ys[-1]),color=color,ha='right',fontsize=10)
a.set_xlabel('恢复后时间（秒）')
b.set_title('写图调用时三维偏差峰值（米）',loc='left',fontsize=12,pad=9)
b.set_xlim(0,13)
b.scatter([float(r['tilt_20']) for r in exported],[float(r['write_max']) for r in exported],
          color=blue,s=23,alpha=.54,linewidths=0)
x,y = float(suspect['tilt_20']),float(suspect['write_max'])
b.scatter([x],[y],color=red,s=52,zorder=5)
b.text(x-.48, y-.07, '本例  %.2f° / %.2f 米' % (x,y), ha='right',color=red,fontsize=10)
b.set_xlabel('前后各 2 秒的平均加速度方向夹角（度）')
fig.text(.05,.038,'左图首帧对齐仅用于离线诊断。右图取 %d 组断流中允许导出的 %d 组。加速度受运动影响，完整回放也有误差。' % (len(sel),len(exported)),color=slate,fontsize=10)
fig.savefig(root/'gap-diagnostic.png',dpi=144)
