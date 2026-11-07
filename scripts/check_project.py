"""Verificação portátil da estrutura, documentação e sintaxe dos fontes ativos."""
from pathlib import Path
import ast
import json
import re
import subprocess
import sys
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]


def main():
    errors = []
    readmes = sorted((ROOT/'atividades').glob('*/README.md'))
    if len(readmes)!=6:
        errors.append('São necessários seis READMEs de atividades.')
    required = ['Objetivo','Desenvolvimento','Código-fonte','Instruções de execução','Resultados e evidências','Discussão']
    for p in readmes:
        text = p.read_text(encoding='utf-8')
        for title in required:
            if f'## {title}' not in text:
                errors.append(f'{p.relative_to(ROOT)}: seção ausente: {title}')
    docs = [ROOT/'README.md',ROOT/'NOTICE.md',*readmes,ROOT/'docs/MATRIZ_REQUISITOS.md',ROOT/'docs/DEFESA.md']
    link_count = 0
    for p in docs:
        if not p.is_file():
            errors.append(f'Documento ausente: {p}')
            continue
        for dest in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)',p.read_text(encoding='utf-8')):
            dest = dest.strip('<>').split('#',1)[0]
            if not dest or re.match(r'[a-z]+://',dest):
                continue
            link_count += 1
            target = (p.parent/unquote(dest)).resolve()
            if not target.exists():
                errors.append(f'Link ausente em {p.relative_to(ROOT)}: {dest}')
    raw = subprocess.run(['git','ls-files','-z','--cached','--others','--exclude-standard'],cwd=ROOT,
                         capture_output=True,check=True).stdout
    files = [x.decode('utf-8') for x in raw.split(b'\0') if x]
    syntax_count = 0
    secret_pattern = re.compile(r'(?:gh[pousr]_[A-Za-z0-9]{25,}|github_pat_[A-Za-z0-9_]{30,}|-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----)')
    signed_url = re.compile(r'https?://[^\s"<>]+[?&](?:jwt|sig|access_token)=[^\s"<>]+',re.I)
    for relative in files:
        p = ROOT/relative
        if not p.is_file():
            continue
        if p.stat().st_size>=95*1024**2:
            errors.append(f'Arquivo grande para Git normal: {relative}')
        if p.suffix in ['.py','.md','.json','.jsonl','.log','.sh','.yaml','.yml','.txt']:
            text = p.read_text(encoding='utf-8-sig',errors='replace')
            if secret_pattern.search(text) or signed_url.search(text):
                errors.append(f'Possível segredo ou URL assinada: {relative}')
            if p.suffix=='.py' and not any(x in p.parts for x in ['attempts','fontes','assets','baseline_pid','source_snapshot']):
                try:
                    ast.parse(text,filename=relative)
                    syntax_count += 1
                except SyntaxError as e:
                    errors.append(f'Sintaxe: {relative}:{e.lineno}: {e.msg}')
    result = {'all_passed':not errors,'activity_readmes':len(readmes),'local_links_checked':link_count,
              'python_sources_parsed':syntax_count,'files_considered':len(files),'errors':errors}
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if not errors else 1


if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    raise SystemExit(main())
