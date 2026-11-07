"""Remove parâmetros assinados expirados de URLs públicas em metadados copiados."""
from pathlib import Path
import hashlib
import json
from urllib.parse import urlsplit,parse_qs

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=ROOT/'atividades/05_visao_yolo/experimento/resultados/download_manifest.json'
    data=json.loads(p.read_text(encoding='utf-8'))
    changed=False
    for row in data:
        url=row.get('final_url','')
        parsed=urlsplit(url)
        if {'jwt','sig','access_token'} & set(parse_qs(parsed.query)):
            row['final_url']=parsed._replace(query='',fragment='').geturl()
            row['signed_query_removed']=True
            changed=True
    if changed:
        p.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print('Parâmetros temporários removidos; URLs canônicas, tamanhos e hashes preservados.')


if __name__=='__main__':
    main()
