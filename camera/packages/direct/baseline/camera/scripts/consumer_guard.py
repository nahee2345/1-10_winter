"""Independent consumer-side freshness gate. Never grants drive authority."""
class ConsumerGuard:
    required={'status':'FRAME_PROCESSED','graph':'OBSERVATION_GRAPH','geometry':'GEOMETRY_ONLY'}
    def __init__(self,age_ms=150.,wall_ms=150.,future_ms=5.):
        self.age=int(age_ms*1e6);self.wall=int(wall_ms*1e6);self.future=int(future_ms*1e6)
        if min(self.age,self.wall)<=0 or self.future<0:raise ValueError("invalid limits")
        self.high=None;self.parts={};self.first=None;self.deadline=None
        self.last_clock=None;self.clock_advance=None;self.blocked=False;self.state='WAITING_MATCH'
    def invalidate(self,reason):
        self.parts.clear();self.first=None;self.deadline=None
        self.blocked=True;self.state=reason
    def poll(self,now,wall):
        if self.last_clock is not None and now<self.last_clock:
            self.high=None;self.invalidate('CLOCK_RESET');self.blocked=False
            self.last_clock=now;self.clock_advance=wall
            return self.state
        advanced=self.last_clock is None or now>self.last_clock
        if advanced:self.clock_advance=wall
        self.last_clock=now
        if now<=0:self.invalidate('CLOCK_UNAVAILABLE')
        elif wall-self.clock_advance>self.wall:self.invalidate('CLOCK_STALLED')
        elif advanced and self.state in ('CLOCK_RESET','CLOCK_STALLED','CLOCK_UNAVAILABLE'):
            # Wait for a NEW complete measurement after clock recovery.
            # Keep the old high-water mark blocked unless a reset cleared it.
            self.state='WAITING_MATCH'
        elif self.high is not None and not self.blocked:
            if now>self.high+self.age or (self.deadline is not None and now>self.deadline):
                self.invalidate('MEASUREMENT_EXPIRED')
            elif self.first is not None and wall-self.first>self.wall:
                self.invalidate('RECEIPT_EXPIRED')
        return self.state
    def ingest(self,kind,msg,now,wall):
        state=self.poll(now,wall)
        if state in ('CLOCK_RESET','CLOCK_STALLED','CLOCK_UNAVAILABLE'):return state
        if kind not in self.required:raise ValueError('unknown input')
        if not isinstance(msg,dict) or msg.get('state')!=self.required[kind]:
            self.invalidate('SOURCE_INVALID');return self.state
        stamp=msg.get('stamp_ns');until=msg.get('valid_until_ns')
        if type(stamp) is not int or type(until) is not int or stamp<=0 or until<=stamp or until>stamp+self.age:
            self.invalidate('MALFORMED_VALIDITY');return self.state
        if stamp-now>self.future or now>until:
            self.invalidate('INVALID_MEASUREMENT_TIME');return self.state
        if msg.get('diagnostic_only') is not True or msg.get('free_space')!='UNKNOWN':
            self.invalidate('UNEXPECTED_AUTHORITY');return self.state
        if kind=='graph':
            nodes=msg.get('nodes')
            if not isinstance(nodes,list) or not any(isinstance(n,dict) and n.get('kind')=='WHITE' and n.get('state')=='OBSERVED_CANDIDATE' and n.get('last_seen_ns')==stamp for n in nodes):
                self.invalidate('NO_CURRENT_OBSERVATION');return self.state
        if kind=='geometry' and (not isinstance(msg.get('lanes'),list) or not msg['lanes']):
            self.invalidate('NO_CURRENT_GEOMETRY');return self.state
        if self.high is not None and stamp<self.high:
            # Old valid data cannot reopen or prolong any current window.
            return self.state
        if self.high is None or stamp>self.high:
            self.high=stamp;self.parts={};self.first=wall;self.deadline=until
            self.blocked=False;self.state='WAITING_MATCH'
        elif self.blocked:return self.state
        if self.deadline!=until:
            self.invalidate('DEADLINE_MISMATCH');return self.state
        self.parts[kind]=msg
        if len(self.parts)==3:
            g=self.parts['graph'];m=self.parts['geometry']
            if type(g.get('epoch')) is not int or g['epoch']!=m.get('epoch') or g.get('frame')!=m.get('frame') or g.get('frame') not in ('odom','fixture_static'):
                self.invalidate('FRAME_OR_EPOCH_MISMATCH');return self.state
            self.state='MATCHED_DIAGNOSTIC'
        return self.state
    def report(self,now,wall):
        self.poll(now,wall)
        ok=self.state=='MATCHED_DIAGNOSTIC'
        return dict(state=self.state,valid=ok,stamp_ns=self.high if ok else None,
                    valid_until_ns=self.deadline if ok else None,
                    receipt_remaining_ns=max(0,self.wall-(wall-self.first)) if ok else None,
                    diagnostic_only=True,free_space='UNKNOWN',maneuver_permission='NOT_EVALUATED')
