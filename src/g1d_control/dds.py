"""DDS initialisation with the safety rule of Innocate: the simulation never reaches the robot.

  * profile `sim`  : domain != 0 (the robot listens on domain 0), interface `lo` (nothing leaves the PC)
  * profile `real` : domain 0 on a real interface, only if the caller passes allow_real=True
"""

from __future__ import annotations

from typing import Any

from unitree_sdk2py.core.channel import ChannelFactoryInitialize

ROBOT_DOMAIN = 0
_initialised: tuple[int, str] | None = None


def init_dds(profile: dict[str, Any], *, allow_real: bool = False, interface: str | None = None) -> tuple[int, str]:
    """Initialise the DDS participant of this process (once). Returns (domain, interface)."""
    global _initialised
    domain = int(profile["dds"]["domain"])
    iface = interface or profile["dds"]["interface"]
    if profile["target"] == "sim":
        if domain == ROBOT_DOMAIN or iface != "lo":
            raise RuntimeError(f"sim profile must use a domain != {ROBOT_DOMAIN} on 'lo' (got {domain}, {iface})")
    elif not allow_real:
        raise RuntimeError("real robot profile: pass --real / allow_real=True explicitly")
    if _initialised is not None:
        if _initialised != (domain, iface):
            raise RuntimeError(f"DDS already initialised with {_initialised}, cannot switch to {(domain, iface)}")
        return _initialised
    ChannelFactoryInitialize(domain, iface)
    _initialised = (domain, iface)
    return _initialised
