"""Isometric diagram from SDF visual boxes. No camera inference or navigation input."""
from pathlib import Path
import sys
import tempfile
from xml.etree import ElementTree

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

from fixture import case, prepare


def scene(ax, name, title, note):
    c = case(name)
    with tempfile.TemporaryDirectory() as folder:
        prepare(c, Path(folder))
        world = ElementTree.parse(Path(folder)/'replay.world')
    if c.get('reentry'):
        from matplotlib.patches import Rectangle
        for x,y,l,w in c['edges']+c['boxes']:
            color = '#de7537' if [x,y,l,w] in c['boxes'] else '#80909c'
            ax.add_patch(Rectangle((x-l/2,y-w/2),l,w,color=color))
        ax.plot(*zip(*c['route'][:7]),'o--',color='#00776d',ms=4)
        for i,(x,y) in enumerate(c['route'][1:7]):
            ax.text(x+.6,y+.6,f'WP{i}',fontsize=8)
        ax.set(xlim=(42,87),ylim=(-17,12),aspect='equal',title=title)
        ax.set_xlabel(note)
        return
    mid = c['boxes'][0][0] if c['boxes'] else 23
    def point(x,y,z):
        return (x-mid)*.94-y*.44, (x-mid)*.18+y*.49+z
    def face(p,color):
        ax.add_patch(Polygon([point(*v) for v in p], closed=True, facecolor=color))
    def block(x,y,z,l,w,h,colors):
        a,b=x-l/2,x+l/2
        d,e=y-w/2,y+w/2
        u,v=z-h/2,z+h/2
        face([(a,d,u),(b,d,u),(b,d,v),(a,d,v)],colors[0])
        face([(a,d,u),(a,e,u),(a,e,v),(a,d,v)],colors[1])
        face([(a,d,v),(b,d,v),(b,e,v),(a,e,v)],colors[2])
    wall=['#60778a','#394e65','#abbcc7']
    solid=['#de7537','#ad4820','#ffc58a']
    ax.set(xlim=(-14,14),ylim=(-5.4,10),aspect='equal')
    ax.axis('off')
    face([(mid+x,y,0) for x,y in [(-12,-3.25),(12,-3.25),(12,6.05),(-12,6.05)]],'#e3ebf0')
    for x in range(-11,12,2):
        ax.plot(*zip(point(mid+x,-.2,.02),point(mid+x+.95,-.2,.02)),lw=1.5,c='#7a99aa')
    models=world.findall('.//model')[1:]
    for m in models:
        x,y,z,*_=map(float,m.findtext('pose').split())
        l,w,h=map(float,m.findtext('.//visual/geometry/box/size').split())
        if l>30:
            x,l=mid,24
            if y<0:
                continue
        block(x,y,z,l,w,h,wall if l==24 else solid)
    x=mid-7
    for j in (0,.94):
        for y in (.375,-.375):
            block(x+j,y,.24,.48,.16,.48,['#152739']*3)
    block(x+.47,0,.4,1.2,.6,.25,['#007a77','#035862','#30c7af'])
    for _,y,l,w in c['edges']:
        if y<0:
            block(mid,y,.08,24,w,.16,wall)
    ax.text(-13.6,9,title,fontsize=15,fontweight='bold',color='#163448')
    ax.text(-13.6,7.65,note,fontsize=10,color='#49657a')


if __name__=='__main__':
    fig,axs=plt.subplots(6,2,figsize=(13,21))
    for ax,params in zip(axs.flat,[
        ('libre','01    Control','9,30 m entre las caras internas'),
        ('camion','02    Remolque lateral','9 × 2,50 × 2 m  ·  paso de 6,35 m a la izquierda'),
        ('medio','03    Bloque intermedio','2 × 2 m  ·  destino libre'),
        ('cierre','04    Cierre completo','Barrera transversal de 9,60 m'),
        ('estrecho','05    Paso estrecho','2,40 m entre obstáculos'),
        ('retirada_lateral','06    Retirada tras la adopción','Estado inicial  ·  retirada con confirmación del plan'),
        ('reingreso_wp2_libre','07   Reingreso sin camión','Vista superior · metros'),
        ('reingreso_wp2_camion','08   Reingreso con camión','Volumen hipotético · 13 × 2,5 m'),
        ('reingreso_wp2_retraido','09   Retraído','Volumen desplazado un metro'),
        ('reingreso_wp2_cierre','10   Cierre','Control imposible · barrera completa'),
        ('reingreso_wp2_cara','11   Cara próxima al punto','1,10 m hacia el sur'),
        ('reingreso_wp2_extremo','12   Extremo próximo al paso','0,83 m al este respecto de cara')]):
        scene(ax,*params)
    fig.suptitle('SALUS     /     Mundos de ensayo',fontsize=21,x=.04,ha='left',color='#163448')
    fig.text(.04,.02,'Geometría SDF  ·  Vista esquemática, pared cercana en corte  ·  Rover ilustrativo en verde  ·  Eje de referencia agregado',color='#49657a')
    fig.tight_layout(rect=[.02,.045,.98,.96])
    fig.savefig(sys.argv[1],dpi=110)
