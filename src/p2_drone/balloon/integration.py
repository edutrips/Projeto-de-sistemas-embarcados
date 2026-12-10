"""Small acquisition-to-FSM boundary; image work never runs under heartbeat lock."""
from collections import deque
from dataclasses import dataclass
import threading
from p2_drone.core.types import Timestamp,finite_number
from .tracking import VisualPacket


@dataclass(frozen=True)
class ImageClockMapping:
    """An externally VERIFIED source epoch mapping. Receipt time is not a substitute.

    Q2 camera uses Gazebo simulation time, current PX4 uses host monotonic. A
    fixed offset is INVALID under pause/rate changes; live Q2-04 must validate
    its mapping continuously. This component intentionally cannot infer one.
    """
    source_clock_id: str
    target_clock_id: str
    offset_s: float
    validated_until_target_s: float

    def convert(self,source_s,now):
        finite_number(source_s,'source_s',minimum=0)
        finite_number(self.offset_s,'offset_s')
        finite_number(self.validated_until_target_s,'mapping_validity')
        if not self.source_clock_id or now.clock_id!=self.target_clock_id or now.seconds>self.validated_until_target_s:
            raise ValueError('source clock mapping unvalidated/expired')
        return Timestamp(source_s+self.offset_s,self.target_clock_id)


class ObservationInbox:
    """Single latest immutable frame; short lock, overwrite count, no image work."""
    def __init__(self):
        self._lock=threading.Lock();self._latest=None;self.dropped=0

    def put(self,frame):
        with self._lock:
            if self._latest is not None: self.dropped+=1
            self._latest=frame

    def take(self):
        with self._lock:
            result=self._latest;self._latest=None
            return result


def align_frame(frame,now,mapping,poses):
    if frame.image_stamp_s is None: raise ValueError('missing image source timestamp')
    stamp=mapping.convert(frame.image_stamp_s,now)
    pose=poses.at(stamp)
    if pose is None: raise ValueError('no observed pose bracket for image')
    return VisualPacket(frame,stamp,pose,True)


class DetectorWorker:
    """Bounded one-job vision worker, separate from the existing PX4 executor.

    The caller supplies normalized RGB using Q2-01 acquisition. No detector work
    or waiting occurs in submit() or under the PX4 heartbeat lock. Errors remain
    explicit for the mission supervisor; a failed worker supplies no fresh frame.
    """
    def __init__(self,detector,inbox):
        self.detector=detector;self.inbox=inbox
        self.condition=threading.Condition();self.pending=None
        self.stopping=False;self.error=None;self.dropped=0;self.processed=0
        self.thread=None

    def start(self):
        if self.thread is not None: raise ValueError('worker already started')
        self.thread=threading.Thread(target=self._run,name='q2-vision',daemon=True)
        self.thread.start()

    def submit(self,rgb,calibration,source_stamp,received=None,current_sim=None):
        with self.condition:
            if self.stopping or self.error is not None: raise RuntimeError('vision worker unavailable')
            if self.pending is not None: self.dropped+=1
            self.pending=(rgb,calibration,source_stamp,received,current_sim)
            self.condition.notify()

    def _run(self):
        try:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda:self.stopping or self.pending is not None)
                    if self.stopping:return
                    job=self.pending;self.pending=None
                result,_,_=self.detector.process(*job)
                self.inbox.put(result);self.processed+=1
        except Exception as exc:
            self.error=str(exc)

    def close(self):
        with self.condition:
            self.stopping=True;self.condition.notify_all()
        if self.thread is not None:
            self.thread.join(timeout=2)
            if self.thread.is_alive():raise RuntimeError('vision worker did not stop; downstream must abort')
