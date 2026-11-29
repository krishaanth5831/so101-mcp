"""Load config/so101.yaml (or the file given with --config)."""
import pathlib

import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = REPO / "config" / "so101.yaml"


def load(path=None):
    path = pathlib.Path(path or DEFAULT_CONFIG).expanduser()
    cfg = yaml.safe_load(path.read_text())
    cfg["_path"] = str(path)
    cfg.setdefault("keep_out_boxes", [])
    cfg["keep_out_boxes"] = cfg["keep_out_boxes"] or []
    return cfg
