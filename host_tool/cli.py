"""Compatibility entry only. Implementation: host_app.app.cli."""
import sys
from host_app.app import cli as _implementation
if __name__ == "__main__":
    raise SystemExit(_implementation.main())
else:
    sys.modules[__name__] = _implementation
