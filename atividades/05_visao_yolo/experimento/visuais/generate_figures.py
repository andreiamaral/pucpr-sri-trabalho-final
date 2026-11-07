"""Figures from frozen logs and held-out predictions; no inference or tuning."""
from pathlib import Path
import csv,hashlib,importlib.util,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Patch
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'visuais'
def read(p):return json.loads(p.read_text(encoding='utf-8'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(fig,name):
    fig.savefig(OUT/name,dpi=160,bbox_inches='tight',facecolor='white');plt.close(fig)

def main():
    train=read(ROOT/'resultados/training_selection.json');evaluation=read(ROOT/'resultados/evaluation_selection.json')
    metrics_path=ROOT/'resultados/contagens/metrics.json'
    metrics=read(metrics_path);manifest=read(ROOT/'resultados/dataset_manifest_selected.json')
    csvpath=ROOT/train['attempt']/'training/results.csv'
    with csvpath.open() as f:rows=[{k.strip():float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(1,2,figsize=(12,4.7));epochs=[r['epoch'] for r in rows]
    for col,label,color in [('train/box_loss','Treino · caixas','#185b8a'),('val/box_loss','Validação · caixas','#c76a16')]:
        axes[0].plot(epochs,[r[col] for r in rows],label=label,color=color)
    axes[0].set(xlabel='Época',ylabel='Perda de localização',title='Treino e validação');axes[0].legend()
    for col,label,color in [('metrics/mAP50(B)','mAP50','#185b8a'),('metrics/mAP50-95(B)','mAP50:95','#16847d')]:
        axes[1].plot(epochs,[r[col] for r in rows],label=label,color=color)
    axes[1].set(xlabel='Época',ylabel='mAP na validação',ylim=(0,1),title='Seleção por validação');axes[1].legend()
    for ax in axes:ax.grid(alpha=.2)
    fig.suptitle('YOLO12n · fine-tuning didático na RTX 5080',weight='bold')
    fig.text(.5,-.02,'Métricas nativas Ultralytics. O conjunto de teste não selecionou o checkpoint.',ha='center',fontsize=9)
    fig.tight_layout();save(fig,'curvas_treino.png')

    thresholds=metrics['thresholds'];primary=next(t for t in thresholds if t['confidence_threshold']==.25)
    fig,axes=plt.subplots(1,2,figsize=(13,5.6),gridspec_kw={'width_ratios':[1,1.45]})
    for key,label,color in [('precision','Precisão','#185b8a'),('recall','Recall','#c76a16'),('f1','F1','#16847d')]:
        axes[0].plot([t['confidence_threshold'] for t in thresholds],[t['micro'][key] for t in thresholds],'-o',label=label,color=color)
    axes[0].set(xlabel='Confiança mínima predefinida',ylabel='Proporção',ylim=(0,1),xticks=[.25,.5,.75],title='Resultados micro no teste');axes[0].legend();axes[0].grid(alpha=.2)
    classes=primary['per_class'];y=np.arange(len(classes));tp=np.array([c['tp'] for c in classes]);fn=np.array([c['fn'] for c in classes]);fp=np.array([c['fp'] for c in classes])
    axes[1].barh(y,tp,label='TP · acertos',color='#16847d');axes[1].barh(y,fn,left=tp,label='FN · omissões',color='#d79c33');axes[1].barh(y,-fp,label='FP · falsas detecções',color='#b94c58')
    axes[1].set(yticks=y,yticklabels=[c['class_name'] for c in classes],xlabel='Quantidade (FP à esquerda de zero)',title='Por classe · confiança ≥ 0,25');axes[1].axvline(0,color='#303b49',lw=.7);axes[1].invert_yaxis();axes[1].legend(loc='lower right',fontsize=8)
    axes[1].grid(axis='x',alpha=.2)
    fig.suptitle('Detecção de objetos · acertos e erros frente às anotações',weight='bold')
    fig.text(.5,-.02,'Associação por classe, confiança decrescente e IoU ≥ 0,50. Nomes de classe preservados do dataset.',ha='center',fontsize=9)
    fig.tight_layout();save(fig,'metricas_teste.png')

    spec=importlib.util.spec_from_file_location('independent_match',ROOT/'audit_detection.py');audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)
    predictions={r['image_path']:r for r in [json.loads(s) for s in (ROOT/evaluation['predictions_path']).read_text().splitlines() if s.strip()]}
    selected=read(ROOT/'ros/selection.json')['images'][:6];lookup={r['image_path']:r for r in manifest['images']}
    fig,axes=plt.subplots(2,3,figsize=(15,10.5));sample=[]
    for ax,item in zip(axes.flat,selected):
        row=lookup[item['path']];prediction=predictions[item['path']]
        gt=[{'class_id':r['class_id'],'xyxy':r['xyxy_pixels']} for r in row['labels']]
        pred=[{'class_id':r['class_id'],'xyxy':r['xyxy_pixels'],'score':r['confidence']} for r in prediction['predictions']]
        matched,fp_indices,fn_indices=audit.associate(gt,pred,.25);tp_indices={r['prediction_index'] for r in matched}
        ax.imshow(Image.open(ROOT/item['path']).convert('RGB'));ax.axis('off')
        for index,p in enumerate(pred):
            if p['score']<.25:continue
            color='#02c98d' if index in tp_indices else '#ef4772';x1,y1,x2,y2=p['xyxy'];ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,fill=False,color=color,lw=1.4))
            ax.text(x1,max(0,y1-2),f"{manifest['classes'][p['class_id']]} {p['score']:.2f}",color='white',fontsize=5.5,bbox={'facecolor':color,'alpha':.8,'pad':.6,'edgecolor':'none'})
        for index in fn_indices:
            g=gt[index];x1,y1,x2,y2=g['xyxy'];ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,fill=False,color='#ffb32d',lw=1.4,linestyle='--'))
        ax.set_title(f"SHA {item['sha256'][:8]} · TP {len(matched)} | FP {len(fp_indices)} | FN {len(fn_indices)}",fontsize=10)
        sample.append({'image_path':item['path'],'image_sha256':item['sha256'],'tp':len(matched),'fp':len(fp_indices),'fn':len(fn_indices)})
    fig.suptitle('Amostra fixa do teste · primeiras 6 imagens por SHA-256',weight='bold',fontsize=16)
    fig.legend(handles=[Patch(facecolor='#02c98d',label='Detecção associada (TP)'),Patch(facecolor='#ef4772',label='Detecção não associada (FP)'),Patch(facecolor='#ffb32d',label='Rótulo omitido (FN, tracejado)')],loc='lower center',ncol=3)
    fig.text(.5,.055,'Confiança ≥ 0,25; IoU ≥ 0,50. Acertos/erros são relativos aos rótulos disponíveis, que podem conter ruído.',ha='center',fontsize=10)
    fig.tight_layout(rect=[0,.08,1,.97]);save(fig,'amostra_teste.png')
    evidence={'inputs':{str(p.relative_to(ROOT)):sha(p) for p in [Path(__file__),ROOT/'audit_detection.py',csvpath,metrics_path,ROOT/'resultados/dataset_manifest_selected.json',ROOT/evaluation['predictions_path'],ROOT/'ros/selection.json']},'sample':sample,'outputs':{p.name:sha(p) for p in OUT.glob('*.png')},'scope':'Figures only from preserved training history and frozen test outputs; no model or threshold selection.'}
    (OUT/'proveniencia_figuras.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(evidence,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
