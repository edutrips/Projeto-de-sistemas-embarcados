"""Observed SITL time contract. No geometry/reference inputs.

PX4 GZBridge sets CLOCK_MONOTONIC from gz Clock.sim on each callback.
XRCE serialization adds -TimesyncStatus.estimated_offset to uORB timestamps.
We undo that published offset, continuously checking it against bridged /clock.
The default reproduces the historical XRCE path. Live Q2 now explicitly uses
direct_sim=True and UXRCE_DDS_SYNCT=0, so PX4 hrt equals Gazebo simulation time.
This is specific to SITL, never a physical-aircraft clock.
"""
from collections import deque
from math import isfinite
from p2_drone.core.types import Timestamp


class SimTimeLink:
    clock_id = 'gazebo-q2'
    def __init__(self, *, direct_sim=False):
        self.direct_sim=direct_sim
        self.sim = None
        self.received = None
        self.offset_us = None
        self.sync_received = None
        self.samples = deque(maxlen=3000)
        self.residuals = []
        self.offset_steps = []
        self.problem = 'waiting_for_clocks'
        self.fatal = None
        self.checked = 0
        self.last_sync_source_us = None
        self.rejected_sync = []
        self.sync_repetitions = 0
        self.source_samples={}

    def observe_source(self, key, source_us, host):
        """DDS_SYNCT=0: compare unshifted PX4 hrt against Gazebo every sample."""
        if not self.direct_sim:return
        source_us=int(source_us)
        if self.sim is None:return
        residual=source_us*1e-6-self.sim
        if not -.15 <= residual <= .02:
            self.problem='direct_source_stale_or_future';self.checked=0;return
        previous=self.source_samples.get(key)
        if previous is not None and source_us<previous:
            self.fatal='direct_source_regression';return
        if source_us==previous:return
        self.source_samples[key]=source_us
        self.residuals.append(residual)
        self.offset_us=0;self.sync_received=host;self.checked+=1

    def clock(self, sim, host):
        if not all(isfinite(v) for v in (sim, host)) or sim < 0:
            self.fatal = 'invalid_sim_clock'; return
        if self.sim is not None and sim < self.sim:
            self.fatal = 'sim_clock_reset'; return
        if self.sim is None or sim > self.sim:
            self.sim, self.received = sim, host
            self.samples.append((host, sim))

    def sync(self, dds_us, offset_us, host, source_protocol=2):
        if self.direct_sim:return
        # Only the DDS offset belongs to serialization of these messages.
        # Check a candidate before replacing the working mapping. A reset of
        # PX4's timesync filter can publish offset=0 for one cycle.
        if source_protocol != 2:
            self.rejected_sync.append(dict(host_s=host,reason='non_dds_sync',protocol=source_protocol))
            return
        if int(offset_us)==0:
            self.checked=0;self.problem='xrce_filter_uninitialized'
            self.rejected_sync.append(dict(host_s=host,reason=self.problem,dds_us=int(dds_us),offset_us=int(offset_us)))
            return
        source_us = int(dds_us)+int(offset_us)
        residual = source_us*1e-6-self.sim if self.sim is not None else None
        if residual is None or abs(residual) > .04:
            self.checked=0;self.problem='px4_gz_clock_residual'
            self.rejected_sync.append(dict(host_s=host,reason=self.problem,dds_us=int(dds_us),offset_us=int(offset_us),residual_s=residual))
            return
        if self.last_sync_source_us is not None and source_us < self.last_sync_source_us:
            self.checked=0;self.problem='xrce_source_regression'
            self.rejected_sync.append(dict(host_s=host,reason=self.problem,source_us=source_us))
            return
        repeated = source_us == self.last_sync_source_us
        if repeated:
            self.sync_repetitions += 1
            # Repeated hrt source can have a one-microsecond DDS quantization
            # change exactly compensated by its offset. It is not new time.
            if abs(int(offset_us)-(self.offset_us or 0)) > 1:
                self.checked=0;self.problem='xrce_repeated_source_offset_change';return
        if self.offset_us is not None:
            self.offset_steps.append(abs(offset_us-self.offset_us)*1e-6)
            if self.offset_steps[-1] > .02:
                self.problem = 'xrce_offset_step'; self.checked = 0
        self.offset_us, self.sync_received = int(offset_us), host
        self.residuals.append(residual)
        self.last_sync_source_us=source_us
        if not repeated:self.checked += 1

    def rate(self):
        if len(self.samples) < 2: return None
        newest = self.samples[-1]
        older = next((s for s in reversed(self.samples) if newest[0]-s[0] >= 1), None)
        return (newest[1]-older[1])/(newest[0]-older[0]) if older else None

    def valid(self, host):
        if self.fatal: self.problem = self.fatal; return False
        if self.received is None or host-self.received > .15:
            self.problem = 'sim_clock_stale_or_paused'; return False
        if self.sync_received is None or host-self.sync_received > 1.2:
            self.problem = 'xrce_sync_stale'; return False
        if self.checked < 3:
            self.problem = 'clock_validation_warmup'; return False
        rate = self.rate()
        if rate is None or (not self.direct_sim and not .95 <= rate <= 1.05):
            self.problem = 'simulation_rate_changed'; return False
        self.problem = None
        return True

    def decode(self, dds_us, host, maximum_age_s=.15):
        if not self.valid(host): raise ValueError(self.problem)
        source = (int(dds_us)+self.offset_us)*1e-6
        if not -.02 <= self.sim-source <= maximum_age_s:
            raise ValueError('decoded_px4_sample_stale_or_future')
        return Timestamp(source, self.clock_id)

    def now(self):
        if self.sim is None: raise ValueError('simulation clock unavailable')
        return Timestamp(self.sim, self.clock_id)

    def host_at(self, sim):
        # Used only to REPORT end-to-end latency, not to stamp images/poses.
        for a,b in zip(self.samples, list(self.samples)[1:]):
            if a[1] <= sim <= b[1] and b[1] > a[1] and b[0]-a[0] <= .05:
                return a[0]+(sim-a[1])/(b[1]-a[1])*(b[0]-a[0])
        return None

    def sim_at(self, host):
        for a,b in zip(self.samples,list(self.samples)[1:]):
            if a[0]<=host<=b[0] and 0<b[0]-a[0]<=.05:
                return a[1]+(host-a[0])/(b[0]-a[0])*(b[1]-a[1])
        return None

    def watchdog_host_at(self, sim):
        # Host supervision uses observed pairs and the unchanged 150ms clock
        # freshness bound, independently of simulation rate. Never fabricate
        # a host source newer than the latest received /clock observation.
        if self.sim is not None and self.sim <= sim <= self.sim+.02:
            return self.received
        for a,b in zip(self.samples,list(self.samples)[1:]):
            if a[1]<=sim<=b[1] and b[1]>a[1] and b[0]-a[0]<=.15:
                return a[0]+(sim-a[1])/(b[1]-a[1])*(b[0]-a[0])
        return None
