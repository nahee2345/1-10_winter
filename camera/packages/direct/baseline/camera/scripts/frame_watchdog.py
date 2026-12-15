"""Independent measurement-clock and monotonic freshness policy; no drive authority."""
class FrameWatchdog:
    def __init__(self,max_age_ms=150.,timeout_ms=150.,future_ms=5.):
        self.age=int(max_age_ms*1e6);self.timeout=int(timeout_ms*1e6);self.future=int(future_ms*1e6)
        if min(self.age,self.timeout)<=0 or self.future<0:raise ValueError("invalid watchdog limits")
        self.last_clock=None;self.high_stamp=None;self.last_rx=None
        self.good_stamp=None;self.good_wall=None;self.start_wall=None;self.state="WAITING_IMAGE"
    def fail(self,reason):
        self.good_stamp=None;self.good_wall=None;self.state=reason
        return reason
    def clock(self,now):
        if self.last_clock is not None and now<self.last_clock:
            self.high_stamp=None;self.last_rx=None;self.start_wall=None
            self.last_clock=now;return self.fail("CLOCK_RESET")
        self.last_clock=now
        return None
    def age_reason(self,stamp,now):
        if stamp<=0 or now<=0:return "CLOCK_OR_STAMP_UNAVAILABLE"
        if stamp-now>self.future:return "FUTURE_IMAGE"
        if now-stamp>self.age:return "STALE_IMAGE"
        return None
    def begin(self,stamp,now,wall):
        self.last_rx=wall
        reset=self.clock(now)
        if reset:return reset
        reason=self.age_reason(stamp,now)
        if reason:return self.fail(reason)
        if self.high_stamp is not None and stamp<=self.high_stamp:
            return self.fail("DUPLICATE_IMAGE" if stamp==self.high_stamp else "OUT_OF_ORDER_IMAGE")
        self.high_stamp=stamp;self.start_wall=wall
        return None
    def finish(self,stamp,now,wall):
        reset=self.clock(now)
        if reset:return reset
        reason=self.age_reason(stamp,now)
        if reason:return self.fail(reason)
        if self.high_stamp!=stamp or self.start_wall is None:return self.fail("UNMATCHED_FRAME")
        if wall-self.start_wall>self.timeout:return self.fail("PROCESSING_TIMEOUT")
        self.good_stamp=stamp;self.good_wall=wall;self.state="FRAME_PROCESSED"
        return None
    def poll(self,now,wall):
        reset=self.clock(now)
        if reset:return reset
        if self.last_rx is None:
            return self.state
        if wall-self.last_rx>self.timeout:return self.fail("IMAGE_TIMEOUT")
        if self.good_stamp is not None:
            reason=self.age_reason(self.good_stamp,now)
            if reason:return self.fail(reason)
            if wall-self.good_wall>self.timeout:return self.fail("OUTPUT_TIMEOUT")
        return self.state
    def report(self,now,wall):
        return dict(state=self.state,stamp_ns=self.good_stamp,clock_now_ns=now,
                    valid_until_ns=self.good_stamp+self.age if self.good_stamp is not None else None,
                    measurement_age_ns=now-self.good_stamp if self.good_stamp is not None else None,
                    receive_gap_ns=wall-self.last_rx if self.last_rx is not None else None,
                    diagnostic_only=True,free_space="UNKNOWN",maneuver_permission="NOT_EVALUATED")
