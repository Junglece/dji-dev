"""Compatibility entry only. Implementation: host_app.core.ota_host."""
import sys
from host_app.core import ota_host as _implementation
sys.modules[__name__] = _implementation
