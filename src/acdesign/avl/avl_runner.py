import subprocess
from pathlib import Path

from loguru import logger

from acdesign.environment import AVL_PROGRAM, avl_workspace

# AVL output that means the run did not do what was asked. A missing AFILE
# prints "File OPEN error" and "Airfoil file not found", then AVL carries on
# with a flat plate.
_FATAL_MARKERS = (
    "Open error on file",
    "File not processed",
    "File OPEN error",
    "not found",
    # too few spanwise vortices for a surface's sections: AVL stops reading the
    # geometry and carries on without a configuration
    "Insufficient number of spanwise vortices",
)


class AVLError(RuntimeError):
    pass


def run_avl(
    commands: list[str],
    workspace: Path | str | None = None,
    timeout: float | None = 900,
) -> str:
    """Run AVL with the given commands and return its console output.

    Args:
        commands: AVL commands, one per line. End with "QUIT" so AVL exits.
        workspace: Directory AVL runs in; defaults to AVL_WORKSPACE.
        timeout: Seconds before AVL is killed and AVLError raised. AVL loops
            forever if it reaches the end of its input at a prompt.

    Raises:
        AVLError: AVL failed to start, timed out, exited with an error, printed
            anything on stderr, printed an ERROR, could not open a file,
            reported that something was "not found", or had too few spanwise
            vortices for a surface's sections.
            Other "**" messages from AVL are logged as warnings.
    """
    workspace = avl_workspace(workspace)
    try:
        result = subprocess.run(
            [AVL_PROGRAM],
            input="\n".join(commands) + "\n",
            capture_output=True,
            text=True,
            cwd=workspace,
            timeout=timeout,
        )
    except subprocess.TimeoutExpired as ex:
        raise AVLError(f"AVL did not finish within {timeout} s in {workspace}") from ex
    except OSError as ex:
        raise AVLError(f"Could not start AVL ({AVL_PROGRAM}): {ex}") from ex

    if result.returncode != 0 or result.stderr.strip():
        raise AVLError(
            f"AVL exited with code {result.returncode}: {result.stderr.strip()}"
        )

    lines = [l.strip() for l in result.stdout.splitlines()]
    messages = [l for l in lines if l.startswith("**")]
    fatal = [l for l in lines if l.startswith("ERROR") or any(k in l for k in _FATAL_MARKERS)]
    if fatal:
        raise AVLError("AVL reported: " + "; ".join(dict.fromkeys(fatal)))
    for message in dict.fromkeys(messages):
        logger.warning(f"AVL: {message}")

    return result.stdout
