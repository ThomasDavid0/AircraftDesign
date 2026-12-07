from os import getenv
from pathlib import Path

from dotenv import load_dotenv

# Variables already set in the shell take precedence over .env
load_dotenv()

AVL_PROGRAM = getenv("AVL_PROGRAM", "avl")
AVL_WORKSPACE = getenv("AVL_WORKSPACE", "/tmp/avl_workspace")


def avl_workspace(path: Path | str | None = None) -> Path:
    """The AVL working directory (AVL_WORKSPACE unless path is given), created if missing."""
    workspace = Path(path or AVL_WORKSPACE)
    workspace.mkdir(parents=True, exist_ok=True)
    return workspace
