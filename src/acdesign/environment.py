import sys
from os import getenv
from pathlib import Path
from tempfile import gettempdir

from dotenv import load_dotenv

# Variables already set in the shell take precedence over .env
load_dotenv()


def _default_avl() -> str:
    """The binary in this repository's avl folder if running from a checkout on
    Linux or Windows, else whatever `avl` is on the path."""
    name = {"linux": "avl", "win32": "avl.exe"}.get(sys.platform)
    here = Path(__file__).parents[2] / "avl" / name if name else None
    return str(here) if here is not None and here.is_file() else "avl"


AVL_PROGRAM = getenv("AVL_PROGRAM") or _default_avl()
AVL_WORKSPACE = getenv("AVL_WORKSPACE") or str(Path(gettempdir()) / "avl_workspace")


def avl_workspace(path: Path | str | None = None) -> Path:
    """The AVL working directory (AVL_WORKSPACE unless path is given), created if missing."""
    workspace = Path(path or AVL_WORKSPACE)
    workspace.mkdir(parents=True, exist_ok=True)
    return workspace
