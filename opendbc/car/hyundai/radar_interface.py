import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, RadarType

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self._radar_mode = self._mode_from_flags()
    self._configure_radar()

  def _mode_from_flags(self) -> int | None:
    if self.CP_SP.flags & HyundaiFlagsSP.RADAR_DISABLED:
      return RadarType.OFF
    if self.CP_SP.flags & HyundaiFlagsSP.RADAR_LEAD_ONLY:
      return RadarType.LEAD_ONLY
    if self.CP_SP.flags & HyundaiFlagsSP.RADAR_FULL_RADAR:
      return RadarType.FULL_RADAR
    # no mode param (opendbc tests / direct setup): upstream default, tracks when detected
    return RadarType.FULL_RADAR if self.tracks_available else None

  def _configure_radar(self) -> None:
    self.rcp = None
    self.trigger_msg = 0
    if self._radar_mode == RadarType.OFF:
      return

    self.rcp = None if self.CP.radarUnavailable else get_radar_can_parser(self.CP)
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
    if self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)

  @property
  def radar_mode(self) -> int | None:
    return self._radar_mode

  def set_radar_mode(self, radar_mode: int) -> bool:
    if radar_mode not in (RadarType.OFF, RadarType.LEAD_ONLY, RadarType.FULL_RADAR):
      raise ValueError(f"invalid Hyundai radar mode: {radar_mode}")
    if radar_mode == self._radar_mode:
      return False

    mode_mask = (HyundaiFlagsSP.RADAR_LEAD_ONLY | HyundaiFlagsSP.RADAR_FULL_RADAR | HyundaiFlagsSP.RADAR_DISABLED).value
    self.CP_SP.flags &= ~mode_mask
    if radar_mode == RadarType.LEAD_ONLY:
      self.CP_SP.flags |= HyundaiFlagsSP.RADAR_LEAD_ONLY.value
    elif radar_mode == RadarType.FULL_RADAR:
      self.CP_SP.flags |= HyundaiFlagsSP.RADAR_FULL_RADAR.value
    else:
      self.CP_SP.flags |= HyundaiFlagsSP.RADAR_DISABLED.value

    self._radar_mode = radar_mode
    self.refresh_tracks()
    self.pts.clear()
    self.updated_messages.clear()
    self._configure_radar()
    return True

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.use_radar_interface_ext:
      return self.update_ext(rcp, ret)

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret
