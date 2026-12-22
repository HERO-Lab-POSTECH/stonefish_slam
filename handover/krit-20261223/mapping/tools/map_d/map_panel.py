"""Display the already scored PSC grid, in the evaluation frame only."""
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Rectangle
from score import sr, indices


def panel(directory, route, title, variant="baseline"):
    if variant not in ("baseline","local"):
        raise ValueError(variant)
    diagnostic = variant == "local"
    base = directory.parents[1]/(title+".local")
    score_file = Path(str(base)+".score.json") if diagnostic else directory/"score_regions.json"
    source = Path(str(base)+".npz") if diagnostic else directory/"PSC.npz"
    figure = Path(str(base)+".png") if diagnostic else directory/"map.png"
    data = json.loads(score_file.read_text())
    scores = data['regions']['PSC']
    sm = sr.sm
    g = sm.hp.first_geom(sm.IN)
    truth = sm.hp.truth(sm.IN,g)
    mask = sr.regions(g,truth,route)['plan']
    xy = np.stack(np.meshgrid(*g.column_centers(), indexing='ij'), -1).reshape(-1,2)
    with np.load(source) as z:
        ix = indices(z,xy,np.array(data['rotation']),np.array(data['shift']))
        shown = mask & (ix>=0) & (z['p'][ix]>=.5)
        h = np.where(shown,z['med'][ix],np.nan)
    gt = np.where(mask,truth['t_star'].reshape(-1),np.nan)
    hit = abs(h-gt)<=.3
    assert shown.sum()==scores['plan']['shown'] and hit.sum()/shown.sum()==scores['plan']['hit']
    plt.rcParams.update({'font.family':'Apple SD Gothic Neo','axes.unicode_minus':False,
                         'text.color':'#163340','axes.labelcolor':'#163340','axes.edgecolor':'#adc3cb',
                         'xtick.color':'#47616d','ytick.color':'#47616d'})
    x0,x1,y0,y1 = data['rect']
    mid = (x0+x1)/2,(y0+y1)/2
    x,y = g.column_centers()
    r = g.resolution/2
    extent = [x.min()-r,x.max()+r,y.min()-r,y.max()+r]
    fig, axes = plt.subplots(1,3,figsize=(12.8,5.5),layout='constrained')
    fig.suptitle(title+('  이웃 높이 진단' if diagnostic else '  기준 PSC')+'    |    소나 + 스테레오  ·  SLAM 최종 자세',size=18,weight='bold')
    depth = np.r_[gt[mask],h[shown]]
    cmap = plt.get_cmap('viridis_r')
    options = dict(extent=extent, origin='lower', interpolation='nearest')
    for ax,field,name in zip(axes,[gt,h,np.where(shown,hit,np.nan)],
                             ['평가용 정답','표시한 윗면','높이 오차 판정']):
        img = field.reshape(g.shape[:2]).T
        if ax is axes[-1]:
            results = ax.imshow(img,cmap=ListedColormap(['#cf4b27','#087f79']),
                                norm=BoundaryNorm([-.5,.5,1.5],2),**options)
        else:
            surface = ax.imshow(img,vmin=depth.min(),vmax=depth.max(),cmap=cmap,**options)
        ax.set_facecolor('#e6edf0')
        ax.add_patch(Rectangle((mid[0]-7.5,mid[1]-7.5),15,15,fill=False,ls='--',lw=1.3,ec='#172a40'))
        ax.set(xlim=(x0,x1),ylim=(y0,y1),xlabel='북쪽 x (m)')
        ax.set_title(name,size=14,pad=9)
    axes[0].set_ylabel('동쪽 y (m)')
    fig.colorbar(surface,ax=axes[:2],location='bottom',shrink=.74,aspect=42,
                 label='깊이 (m)      회색은 미표시, 점선은 중앙 15 × 15 m')
    legend = fig.colorbar(results,ax=axes[2],location='bottom',ticks=[0,1],aspect=24)
    legend.set_ticklabels(['0.3 m 초과','0.3 m 이내'])
    stat = scores['plan']
    legend.set_label(f"계획 영역 적중 {stat['hit']:.1%}   ·   덮음 {stat['coverage']:.1%}")
    fig.savefig(figure,dpi=160,facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    panel(Path(sys.argv[1]),sys.argv[2],sys.argv[3],*sys.argv[4:])
