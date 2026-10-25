"""Compatibility entry only. Implementation: host_app.ui.qt_gui."""
import sys
from host_app.ui import qt_gui as _implementation
if __name__ == "__main__":
    raise SystemExit(_implementation.main())
else:
    sys.modules[__name__] = _implementation
