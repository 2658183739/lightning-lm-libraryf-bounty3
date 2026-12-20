"""Rebuild the 7 paired single-core height comparisons from results/single-gaps.csv."""
from charts import rows,plt,start,save,blue,teal,muted,rust,np,Line2D

def plot():
    samples=rows('single-gaps')
    lookup={(r['test'],r['version'],r['channel']):float(r['dz_m']) for r in samples}
    keys=['offline-1','drop2-1','drop6-1','imu2-1','imu6-1','lidar2-1','lidar6-1']
    assert len(lookup)==len(samples)==42
    fig,axs=plt.subplots(1,3,figsize=(15.2,7),gridspec_kw={'width_ratios':[1,1.21,1]})
    fig.subplots_adjust(left=.118,right=.96,top=.73,bottom=.155,wspace=.23)
    start(fig,'高度变化减小的是哪一路输出？','M20 户外闭环  ·  单核离线各 1 次  /  七组首尾 Δz，单位为米  /  各列刻度不同，比较同一列的两版结果')
    for j,(ax,key,cap) in enumerate(zip(axs,['raw','gravity','saved'],['原始 ESKF 前端','独立重力坐标里程计','存图关键帧'])):
        a,b=[np.array([lookup[k,v,key] for k in keys]) for v in ('W3','RC1')]
        limit=[9.0,4.24,1.18][j]
        ax.set_xlim(min(0,min(a),min(b))-.015*limit,limit)
        ax.set_ylim(6.65,-.65)
        ax.set_yticks(range(7),keys if j==0 else ['']*7)
        ax.tick_params(axis='y',length=0,pad=11)
        ax.spines['left'].set_visible(False)
        ax.grid(axis='x',alpha=.65,color='#d6e1e8')
        ax.set_title(cap,fontsize=14,color=blue)
        for i,(x,y) in enumerate(zip(a,b)):
            if abs(x-y)<1e-6:
                ax.scatter(y,i,marker='D',s=32,color=muted,zorder=4)
                ax.text(y+.045*limit,i,f'{y:+.2f}',va='center',ha='left',fontsize=11)
            else:
                ax.plot([x,y],[i,i],color='#93aebe',lw=2,zorder=2)
                for q,c,off,h in [(x,rust,.032,'left'),(y,teal,-.032,'right')]:
                    ax.scatter(q,i,color=c,s=48,zorder=3)
                    ax.text(q+limit*off,i,f'{q:.2f}',color=c,ha=h,va='center',fontsize=10)
    handles=[Line2D([],[],color=c,marker=m,ls='none',label=k) for k,m,c in
            [('W3','o',rust),('RC1','o',teal),('两版一致（差值小于 0.000001 m）','D',muted)]]
    fig.legend(handles=handles,loc='upper right',bbox_to_anchor=(.965,.854),ncol=3,frameon=False,fontsize=10.5)
    save(fig,'07-height','各通道分别取首尾有效样本。重力里程计只使用当时及过去的观测，未写回前端或地图。首尾高度差不能替代有真值的垂向轨迹误差。')
if __name__=='__main__':plot()
