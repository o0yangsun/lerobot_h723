"""Offline shared-endpoint routing candidate. Not connected to SerialLink.

Source, profile, epoch and receipt provenance must come from an external
trusted arbiter; none is present in the current wire frame. Classification
does not authorize motor motion or translate gripper semantics.
"""
from dataclasses import dataclass
import struct

ROUTES={"engineer_legacy":{0x12:(24,"navigation"),0x14:(2,"keyboard"),
                          0x38:(12,"voice"),0x21:(27,"legacy_arm")},
        "vla":{0x21:(27,"vla_arm")}}

@dataclass(frozen=True)
class Routed:
    domain: str
    wire: bytes
    values: tuple

def classify(profile, wire):
    if profile not in ROUTES or type(wire) is not bytes or len(wire)<6:
        return None
    if wire[:2]!=b"\xff\x05" or len(wire)!=wire[3]+6:
        return None
    s=a=0
    for byte in wire[:-2]:
        s=(s+byte)&255; a=(a+s)&255
    if wire[-2:]!=bytes((s,a)):
        return None
    rule=ROUTES[profile].get(wire[2])
    if rule is None or rule[0]!=wire[3]:
        return None
    domain=rule[1];p=wire[4:-2]
    if domain=="navigation": values=struct.unpack("<6i",p)
    elif domain=="keyboard": values=struct.unpack("<H",p)
    elif domain=="voice": values=struct.unpack("<3i",p)
    else:
        values=struct.unpack("<6ibBB",p)
        effort=values[6]
        if domain=="vla_arm" and not -100<=effort<=100:
            return None
        if domain=="legacy_arm" and effort not in (0,1):
            return None
    return Routed(domain,wire,values)

class Boundary:
    """Exclusive profile fixture, deliberately no actual source authentication."""
    def __init__(self,ttl):
        if type(ttl) is not int or ttl<=0: raise ValueError("positive test ttl")
        self.ttl=ttl;self.epoch=-1;self.profile=None;self.source=None
        self.last_seq=-1;self.last_received=-1;self.now=0;self.opened=0
    def revoke(self):
        self.profile=None;self.source=None
    def grant(self,epoch,source,profile,now,*,approved,transition_verified):
        if (self.profile is not None or type(epoch) is not int or epoch<=self.epoch
            or type(now) is not int or now<self.now or profile not in ROUTES
            or type(source) is not str or not source or approved is not True
            or transition_verified is not True):
            return False
        self.epoch=epoch;self.profile=profile;self.source=source
        self.now=self.opened=now;self.last_seq=self.last_received=-1
        return True
    def route(self,wire,*,epoch,source,seq,received,now,fresh):
        if type(now) is not int or now<self.now:return None
        self.now=now
        if (self.profile is None or source!=self.source or type(epoch) is not int
            or epoch!=self.epoch or fresh is not True or type(seq) is not int
            or seq<=self.last_seq or type(received) is not int
            or received<self.last_received or not self.opened<=received<=now
            or now-received>=self.ttl):
            return None
        # Consume the event identity even when the frame is invalid.
        self.last_seq=seq;self.last_received=received
        return classify(self.profile,wire)
