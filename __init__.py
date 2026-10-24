"""PhysicalWorks shared assets — data package. Only path helpers live here."""
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def path(rel: str) -> Path:
    """Asset path inside this package: path("scenes/watering/scene.json")."""
    p = (ROOT / rel).resolve()
    if ROOT not in p.parents:
        raise ValueError(f"outside package: {rel}")
    return p


def resolve(ref: str) -> Path:
    """'pkg:<package>:<relative path>' → file path (any installed package), plain paths pass through."""
    if ref.startswith("pkg:"):
        _, pkg, rel = ref.split(":", 2)
        spec = importlib.util.find_spec(pkg)
        if spec is None or not spec.submodule_search_locations:
            raise FileNotFoundError(f"package not installed: {pkg}")
        return Path(list(spec.submodule_search_locations)[0]) / rel
    return Path(ref).expanduser()


def load(rel: str):
    return json.loads(path(rel).read_text(encoding="utf-8"))


def scenes() -> dict:
    return {p.parent.name: load(str(p.relative_to(ROOT))) for p in sorted((ROOT / "scenes").glob("*/scene.json"))}


def objects() -> dict:
    return {p.parent.name: load(str(p.relative_to(ROOT))) for p in sorted((ROOT / "objects").glob("*/object.json"))}


def robot(name: str) -> dict:
    return load(f"robots/{name}.json")
