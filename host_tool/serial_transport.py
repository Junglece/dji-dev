"""Compatibility entry only. Implementation: host_app.core.serial_transport."""
import sys
from host_app.core import serial_transport as _implementation
sys.modules[__name__] = _implementation
