"""Integra cópias locais selecionadas; nunca altera as práticas de origem."""
from pathlib import Path
import hashlib
import json
import shutil
import sys

REPO = Path(__file__).resolve().parents[1]
SOURCE = REPO.parent
PAIRS = [
    ("continuidade_aulas_2026-10-18/aula02_turtlesim", "atividades/01_ros2_turtlesim/experimento"),
    ("lidar_cartesiano_2026-10-18", "atividades/02_lidar_navegacao/cartesiano"),
    ("lidar_desvio_2026-10-18", "atividades/02_lidar_navegacao/reativa"),
    ("tf_base_lidar_rodas_2026-10-18", "atividades/03_tf2/frames"),
    ("lidar_odom_2026-10-18", "atividades/03_tf2/acumulacao"),
    ("pid_turtlebot3_2026-10-18", "atividades/04_pid_fuzzy/pid"),
    ("fuzzy_turtlebot3_2026-10-18", "atividades/04_pid_fuzzy/fuzzy"),
    ("hibrido_pid_fuzzy_turtlebot3_2026-10-18", "atividades/04_pid_fuzzy/hibrido"),
    ("deteccao_objetos_2026-10-18", "atividades/05_visao_yolo/experimento"),
]
EXCLUDED_ROOTS = {"auditoria_integracao.json", "AUDITORIA_INTEGRACAO.md", "plano_integracao.json",
                  "registro_integracao.json", "verificacao_integracao.json", "VERIFICACAO_INTEGRACAO.md"}
EXCLUDED_PREFIX = ("integrar_", "write_records", "write_report", "prepare_integration", "revisar_integracao")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    copied, adapted = [], []
    for src_name, dest_name in PAIRS:
        src, dest = SOURCE / src_name, REPO / dest_name
        for p in src.rglob("*"):
            if not p.is_file():
                continue
            rel = p.relative_to(src)
            if any(part in {"__pycache__", ".venv", "ros_logs", "gz_logs"} for part in rel.parts):
                continue
            if p.suffix.lower() in {".zip", ".pyc", ".whl", ".bz2"}:
                continue
            if len(rel.parts) == 1 and (p.name in EXCLUDED_ROOTS or p.name.startswith(EXCLUDED_PREFIX)):
                continue
            q = dest / rel
            q.parent.mkdir(parents=True, exist_ok=True)
            if not q.exists():
                shutil.copy2(p, q)
            copied.append({"source_relative": str(p.relative_to(SOURCE)).replace('\\', '/'),
                           "destination": q.relative_to(REPO).as_posix(), "sha256_original": sha(p), "bytes": p.stat().st_size})
        (dest / "attempts").mkdir(exist_ok=True)
        (dest / "resultados").mkdir(exist_ok=True)
        for p in (dest / "scripts").glob("*.py"):
            text = p.read_text(encoding="utf-8-sig")
            old = "WEBOTS=Path('/home/andre/puc_simulators/webots')"
            if old in text:
                new = "WEBOTS=Path(os.environ.get('WEBOTS_HOME', '/usr/local/webots'))"
                p.write_text(text.replace(old, new), encoding="utf-8")
                adapted.append({"path": p.relative_to(REPO).as_posix(), "change": "WEBOTS_HOME configurável; default /usr/local/webots", "sha256_integrated": sha(p)})
    (REPO / "docs").mkdir(exist_ok=True)
    (REPO / "docs/proveniencia_integracao.json").write_text(json.dumps({"date": "2026-11-07", "originals_untouched": True,
        "copied_files": copied, "adaptations": adapted,
        "note": "Historical logs/snapshots retain their original paths and dates. Active runners allow WEBOTS_HOME. Training/validation data are local-only, excluded from Git; fetch official data to retrain."}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"copied_files": len(copied), "adaptations": len(adapted), "bytes_local": sum(x['bytes'] for x in copied)}, indent=2))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    main()
