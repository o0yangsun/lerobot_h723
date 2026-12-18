"""Offline control-contract candidate. Never imports serial or device classes.

All time values are caller-supplied integer ticks. Epoch, source identity,
fresh_event, approval and transition_verified are TRUSTED test inputs, not
wire fields or a physical authority mechanism. No deployment thresholds.
"""
from dataclasses import dataclass, field
from enum import Enum

class State(str, Enum):
    DISCONNECTED = "DISCONNECTED"
    READ_ONLY = "READ_ONLY"
    ACTIVE = "ACTIVE"
    FAULT_LATCHED = "FAULT_LATCHED"
    RECOVERY_PENDING = "RECOVERY_PENDING"

REQUIRED = {
    "teleop": frozenset(("leader", "follower")),
    "policy": frozenset(("follower",)),
    "reverse": frozenset(("leader",)),
}

@dataclass
class Gate:
    feedback_ttl: int
    action_ttl: int
    idle_ttl: int
    state: State = field(default=State.DISCONNECTED, init=False)
    epoch: int = field(default=-1, init=False)
    now: int = field(default=0, init=False)
    opened_at: int = field(default=0, init=False)
    mode: str | None = field(default=None, init=False)
    grant_at: int = field(default=0, init=False)
    last_action_at: int = field(default=0, init=False)
    last_seq: int = field(default=-1, init=False)
    last_issued: int = field(default=-1, init=False)
    recovery_required: bool = field(default=False, init=False)
    samples: dict = field(default_factory=dict, init=False)
    held: bytes | None = field(default=None, init=False)
    accepted_count: int = field(default=0, init=False)
    reason: str = field(default="", init=False)

    def __post_init__(self):
        for x in (self.feedback_ttl,self.action_ttl,self.idle_ttl):
            if type(x) is not int or x <= 0:
                raise ValueError("positive integer test TTL required")

    def _fresh(self, mode):
        return all(src in self.samples and
                   0 <= self.now-self.samples[src][1] < self.feedback_ttl
                   for src in REQUIRED[mode])

    def _fault(self, reason):
        self.state=State.FAULT_LATCHED
        self.mode=None
        self.reason=reason
        self.recovery_required=True

    def poll(self, now):
        if type(now) is not int or now < self.now:
            raise ValueError("monotonic integer time required")
        self.now=now
        if self.state is State.ACTIVE:
            if not self._fresh(self.mode):
                self._fault("feedback_timeout")
            elif now-self.last_action_at >= self.idle_ttl:
                self._fault("action_idle_timeout")

    def _new_epoch(self, epoch):
        if type(epoch) is not int or epoch <= self.epoch:
            return False
        self.epoch=epoch
        self.opened_at=self.now
        self.samples.clear()
        self.mode=None
        self.last_seq=-1
        self.last_issued=-1
        self.reason=""
        return True

    def connect(self, now, epoch):
        self.poll(now)
        if self.state is not State.DISCONNECTED or not self._new_epoch(epoch):
            return False
        self.state=State.RECOVERY_PENDING if self.recovery_required else State.READ_ONLY
        return True

    def disconnect(self, now):
        self.poll(now)
        self.state=State.DISCONNECTED
        self.mode=None
        self.samples.clear()

    def fault(self, now, epoch, reason):
        self.poll(now)
        if type(epoch) is not int or epoch != self.epoch or self.state is State.DISCONNECTED:
            return False
        self._fault(reason)
        return True

    def begin_recovery(self, now, epoch):
        self.poll(now)
        if self.state is not State.FAULT_LATCHED or not self._new_epoch(epoch):
            return False
        self.state=State.RECOVERY_PENDING
        return True

    def feedback(self, now, epoch, source, seq, received_at, *, fresh_event, valid):
        # Poll BEFORE incorporating a new event: a late arrival cannot hide a gap.
        self.poll(now)
        if (self.state not in (State.READ_ONLY, State.ACTIVE, State.RECOVERY_PENDING)
                or type(epoch) is not int or epoch != self.epoch
                or source not in ("leader","follower") or fresh_event is not True
                or type(seq) is not int or seq < 0 or type(received_at) is not int
                or not self.opened_at <= received_at <= now
                or now-received_at >= self.feedback_ttl):
            return False
        previous=self.samples.get(source)
        if previous and (seq <= previous[0] or received_at < previous[1]):
            return False
        if valid is not True:
            if self.state is State.ACTIVE and source in REQUIRED[self.mode]:
                self._fault("invalid_feedback")
            return False
        self.samples[source]=(seq,received_at)
        return True

    def authorize(self, now, epoch, mode, *, approved, transition_verified):
        self.poll(now)
        if (self.state not in (State.READ_ONLY, State.RECOVERY_PENDING)
                or type(epoch) is not int or epoch != self.epoch
                or mode not in REQUIRED or approved is not True
                or transition_verified is not True or not self._fresh(mode)):
            return False
        self.state=State.ACTIVE
        self.mode=mode
        self.grant_at=self.last_action_at=now
        self.recovery_required=True
        return True

    def action(self, now, epoch, mode, seq, issued_at, payload, *, validated):
        self.poll(now)
        if (self.state is not State.ACTIVE or type(epoch) is not int or epoch != self.epoch
                or mode != self.mode or type(seq) is not int or seq <= self.last_seq
                or type(issued_at) is not int or not self.grant_at <= issued_at <= now
                or issued_at < self.last_issued or now-issued_at >= self.action_ttl or validated is not True
                or type(payload) is not bytes or not payload):
            return False
        self.last_seq=seq
        self.last_issued=issued_at
        self.last_action_at=now
        self.accepted_count+=1
        # Only vehicle commands are retained here. Reverse-leader commands
        # must never replace the vehicle cache. Acceptance is model-local,
        # not a claim of transmission or firmware application.
        if mode in ("teleop","policy"):
            self.held=payload
        return True
