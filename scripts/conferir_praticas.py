"""Recalcula as auditorias dos dados históricos nas cópias integradas."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import datetime as dt
import json
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CHECKS = [
    ("02_cartesiano", "atividades/02_lidar_navegacao/cartesiano/audit_independent.py"),
    ("02_reativa", "atividades/02_lidar_navegacao/reativa/audit_navigation.py"),
    ("03_frames", "atividades/03_tf2/frames/audit_tf.py"),
    ("03_acumulacao", "atividades/03_tf2/acumulacao/audit_mapping.py"),
    ("04_pid", "atividades/04_pid_fuzzy/pid/audit_pid.py"),
    ("04_fuzzy", "atividades/04_pid_fuzzy/fuzzy/audit_fuzzy.py"),
    ("04_hibrido", "atividades/04_pid_fuzzy/hibrido/audit_hibrido.py"),
    ("05_visao", "atividades/05_visao_yolo/experimento/audit_detection.py"),
]


def main():
    out = ROOT / "evidencias" / "conferencia_atividades_1_a_5"
    out.mkdir(parents=True, exist_ok=True)

    def run(item):
        name, relative = item
        p = ROOT / relative
        result = subprocess.run([sys.executable, str(p)], cwd=p.parent, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=240, env=None)
        (out / (name + ".log")).write_bytes(result.stdout)
        report_path = p.parent / "AUDITORIA_INDEPENDENTE.json"
        report = json.loads(report_path.read_text(encoding="utf-8")) if report_path.exists() else {}
        checks = report.get('checks', [])
        failed = [x for x in checks if not x.get('passed', True)]
        return {'name': name, 'script': relative, 'exit_code': result.returncode,
                'all_passed': result.returncode == 0 and report.get('all_passed', True) and not failed,
                'check_count': report.get('check_count'), 'failed': failed}

    with ThreadPoolExecutor(max_workers=3) as executor:
        results = list(executor.map(run, CHECKS))
    report = {'checked_at_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
              'kind': 'fresh_audit_of_historical_simulation_data', 'new_simulation_runs': False,
              'results': results, 'all_passed': all(x['all_passed'] for x in results)}
    (out / "resultado.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['all_passed'] else 1


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    raise SystemExit(main())
