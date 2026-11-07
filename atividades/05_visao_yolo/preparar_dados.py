"""Restaura o dataset público se solicitado e resolve caminhos para esta cópia."""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parent/'experimento'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--download', action='store_true')
    args = p.parse_args()
    if args.download and not (ROOT/'datasets/original/images/train').is_dir():
        manifest = json.loads((ROOT/'resultados/download_manifest.json').read_text(encoding='utf-8'))
        item = next(x for x in manifest if x['kind']=='dataset')
        archive = ROOT/'datasets/construction-ppe.zip'
        urllib.request.urlretrieve(item['source_url'],archive)
        if hashlib.sha256(archive.read_bytes()).hexdigest()!=item['sha256']:
            raise RuntimeError('Dataset baixado difere da versão registrada; não extrair nem treinar.')
        destination = (ROOT/'datasets/original').resolve()
        with zipfile.ZipFile(archive) as z:
            for name in z.namelist():
                rel = Path(name)
                if rel.parts and rel.parts[0]=='construction-ppe':
                    rel = Path(*rel.parts[1:])
                target = (destination/rel).resolve()
                if not target.is_relative_to(destination):
                    raise RuntimeError('Caminho inseguro no arquivo do dataset.')
                if name.endswith('/'):
                    target.mkdir(parents=True,exist_ok=True)
                else:
                    target.parent.mkdir(parents=True,exist_ok=True)
                    with z.open(name) as src, target.open('wb') as out:
                        shutil.copyfileobj(src,out)
    records = json.loads((ROOT/'resultados/dataset_manifest_selected.json').read_text(encoding='utf-8'))
    rows = records['images'] if isinstance(records,dict) else records
    for split in ['train','val','test']:
        selected = [x for x in rows if x['split']==split]
        paths = [ROOT/x['image_path'] for x in selected]
        missing = [str(x) for x in paths if not x.exists()]
        if missing:
            raise RuntimeError(f'{split}: {len(missing)} imagens ausentes. Use --download para reconstruir o conjunto completo.')
        (ROOT/'datasets'/f'{split}.txt').write_text(''.join(str(x)+'\n' for x in paths),encoding='utf-8')
    cfg = json.loads((ROOT/'datasets/selected.yaml').read_text(encoding='utf-8'))
    cfg['path'] = str(ROOT/'datasets')
    (ROOT/'datasets/selected.yaml').write_text(json.dumps(cfg,indent=2)+'\n',encoding='utf-8')
    print('Dados verificados e YAML configurado para',ROOT)


if __name__=='__main__':
    main()
