"""Render measured TF origins and orientations from a declared lookup manifest."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

LABELS={'base_link':'base','base_footprint':'footprint','lidar_link':'LiDAR',
        'wheel_fl_link':'FL','wheel_fr_link':'FR','wheel_rl_link':'RL','wheel_rr_link':'RR'}
COLORS={'base_link':'#D55E00','base_footprint':'#6B7280','lidar_link':'#0072B2'}


def rotation(q):
    x,y,z,w=q
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]


def main():
    p=argparse.ArgumentParser();p.add_argument('manifest',type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();data=json.loads(args.manifest.read_text(encoding='utf-8'))
    args.output.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({'font.size':10,'axes.titlesize':12})
    fig=plt.figure(figsize=(15,6))
    for i,pose in enumerate(data['poses']):
        ax=fig.add_subplot(1,len(data['poses']),i+1,projection='3d')
        points=pose['points'];base=points['base_link']['xyz'];r=rotation(points['base_link']['quaternion_xyzw'])
        for frame,entry in points.items():
            xyz=entry['xyz'];color=COLORS.get(frame,'#009E73')
            ax.scatter(*xyz,color=color,s=45,depthshade=False)
            offset={'base_link':(-.05,-.025,.018),'base_footprint':(-.12,-.04,-.005),'lidar_link':(.015,.01,.008)}.get(frame,(.012,.008,.007))
            ax.text(*(xyz[j]+offset[j] for j in range(3)),LABELS[frame],color='#202A35',fontsize=9)
            if frame!='base_link':
                ax.plot([base[0],xyz[0]],[base[1],xyz[1]],[base[2],xyz[2]],color='#A1A9B1',lw=.8,ls=':')
        for j,(color,label) in enumerate(zip(('#C43C39','#16864B','#315AAB'),('X','Y','Z'))):
            direction=[r[k][j]*.095 for k in range(3)]
            ax.quiver(*base,*direction,color=color,arrow_length_ratio=.16,lw=1.4)
        ax.set_xlim(base[0]-.29,base[0]+.29)
        ax.set_ylim(base[1]-.29,base[1]+.29)
        ax.set_zlim(-.015,.43)
        ax.set_box_aspect((.58,.58,.445))
        ax.view_init(elev=24,azim=-57)
        ax.set_xlabel('X em world (m)',labelpad=6)
        ax.set_ylabel('Y em world (m)',labelpad=6)
        ax.set_zlabel('Z em world (m)',labelpad=6)
        ax.set_title(pose['label']+'\n'+pose['subtitle'],pad=14)
        ax.xaxis.set_major_locator(MaxNLocator(4))
        ax.yaxis.set_major_locator(MaxNLocator(4))
        ax.zaxis.set_major_locator(MaxNLocator(4))
    fig.suptitle('Árvore TF: a montagem acompanha a pose da base',fontsize=19,fontweight='bold',y=.98)
    fig.text(.5,.07,'Origens medidas por tf2 · eixos da base: X vermelho, Y verde, Z azul\nFL/FR: dianteira esquerda/direita · RL/RR: traseira esquerda/direita',ha='center',fontsize=11,color='#4B5563')
    fig.text(.5,.015,'Gazebo Harmonic + ROS 2 Jazzy · modelo didático de montagem rígida · poses impostas para teste, sem condução física',ha='center',fontsize=10,color='#4B5563')
    fig.subplots_adjust(left=.025,right=.975,bottom=.18,top=.80,wspace=.05)
    for ext in ('png','svg'):
        fig.savefig(args.output/f'frames_poses_testadas.{ext}',dpi=160,bbox_inches='tight')
    plt.close(fig)
    print(json.dumps({'poses':len(data['poses']),'output':str(args.output)}))


if __name__=='__main__':
    main()
