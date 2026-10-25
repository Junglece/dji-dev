"""Compatibility entry only. Implementation: host_app.core.protocol."""
import sys
from host_app.core import protocol as _implementation
sys.modules[__name__] = _implementation
