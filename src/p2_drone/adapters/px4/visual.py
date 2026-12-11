"""Minimal Q2 extension of the existing PX4 adapter; never starts/arms itself."""
from dataclasses import replace
from p2_drone.core.types import (Measurement,DataQuality,Yaw,Capability,BackendCapabilities,
                                 CommandResult,CommandStatus,finite_number)
from p2_drone.balloon.control import VisualReference
from .backend import PX4Backend


class VisualPX4Backend(PX4Backend):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.visual_heading=None
        self.visual_yaw_rate=None

    def capabilities(self):
        base=super().capabilities()
        return BackendCapabilities(base.supported|frozenset({Capability.YAW_MEASUREMENT}))

    def read_telemetry(self):
        telemetry=super().read_telemetry()
        measurement=Measurement()
        if self.fresh('position',.25):
            m=self.messages['position']
            try:
                value=Yaw(finite_number(m.heading,'heading'))
                if not self.failure and getattr(m,'heading_good_for_control',False): measurement=Measurement(value,DataQuality.VALID)
                else: measurement=Measurement(None,DataQuality.INVALID,'heading_not_valid_for_control')
            except (AttributeError,ValueError): measurement=Measurement(None,DataQuality.INVALID,'heading_unavailable_or_nonfinite')
        return replace(telemetry,yaw=measurement)

    def send_visual_reference(self,reference):
        if not isinstance(reference,VisualReference):
            return CommandResult('visual_reference',CommandStatus.REJECTED,'typed visual reference required')
        with self.lock:
            # Reuse existing authorization, preparation, freshness and heartbeat.
            result=super().send_reference(reference.trajectory)
            if result.status==CommandStatus.ACCEPTED:
                self.visual_heading=reference.heading.radians
                self.visual_yaw_rate=reference.yaw_rate_rps
            return result

    def _yaw_setpoint(self):
        return super()._yaw_setpoint() if self.visual_heading is None or self.stage!='ACTIVE' else float(self.visual_heading)

    def _yawspeed_setpoint(self):
        if self.stage=='ACTIVE' and self.visual_yaw_rate is not None:return float(self.visual_yaw_rate)
        return super()._yawspeed_setpoint()
