"""Synthetic differential-drive robot telemetry and dead-reckoning lab."""
from dataclasses import dataclass
import csv
import json
import math
from pathlib import Path
import struct
import zlib

PAYLOAD=struct.Struct("!IiiHH")  # sequence, signed left/right ticks, range mm, battery mV
FRAME_SIZE=2+PAYLOAD.size+4

@dataclass(frozen=True)
class Frame:
    seq:int
    left:int
    right:int
    range_mm:int
    battery_mv:int

def encode(f):
    data=PAYLOAD.pack(f.seq,f.left,f.right,f.range_mm,f.battery_mv)
    return b"RT"+data+struct.pack("!I",zlib.crc32(data))

def decode(raw):
    if len(raw)!=FRAME_SIZE or raw[:2]!=b"RT":raise ValueError("bad frame")
    data=raw[2:-4]
    if zlib.crc32(data)!=int.from_bytes(raw[-4:],"big"):raise ValueError("CRC mismatch")
    return Frame(*PAYLOAD.unpack(data))

@dataclass
class Pose:
    x:float=0; y:float=0; yaw:float=0

class Odometry:
    def __init__(self,radius=.0325,track=.18,ticks_per_rev=360):
        if not all(math.isfinite(v) and v>0 for v in (radius,track,ticks_per_rev)):raise ValueError("invalid robot geometry")
        self.distance_per_tick=2*math.pi*radius/ticks_per_rev;self.track=track
        self.pose=Pose();self.last_seq=None
    def update(self,raw):
        f=decode(raw)
        if self.last_seq is not None and f.seq!=self.last_seq+1:raise ValueError("sequence gap or duplicate; pose continuity lost")
        if f.range_mm>5000 or not 5000<=f.battery_mv<=15000:raise ValueError("invalid synthetic telemetry")
        dl=f.left*self.distance_per_tick;dr=f.right*self.distance_per_tick
        ds=(dl+dr)/2;delta=(dr-dl)/self.track
        yaw=self.pose.yaw
        if abs(delta)<1e-12:
            self.pose.x+=ds*math.cos(yaw);self.pose.y+=ds*math.sin(yaw)
        else:
            r=ds/delta
            self.pose.x+=r*(math.sin(yaw+delta)-math.sin(yaw))
            self.pose.y+=r*(math.cos(yaw)-math.cos(yaw+delta))
        self.pose.yaw=math.atan2(math.sin(yaw+delta),math.cos(yaw+delta))
        self.last_seq=f.seq
        flags=[]
        if f.range_mm<=200:flags.append("NEAR_OBSTACLE")
        if f.battery_mv<7100:flags.append("LOW_BATTERY")
        return {"seq":f.seq,"left_ticks":f.left,"right_ticks":f.right,"x_m":self.pose.x,"y_m":self.pose.y,
                "heading_deg":math.degrees(self.pose.yaw),"range_mm":f.range_mm,"battery_mv":f.battery_mv,"flags":";".join(flags)}

def demo():
    simulated=[Frame(1,360,360,900,7900),Frame(2,360,360,700,7800),
               Frame(3,-248,248,600,7700),Frame(4,360,360,150,7050),Frame(5,0,0,145,7000)]
    model=Odometry()
    results=[model.update(encode(f)) for f in simulated]
    return results

if __name__=="__main__":
    result=demo()
    with open("telemetry.csv","w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(result[0]));writer.writeheader();writer.writerows(result)
    print(json.dumps(result,indent=2))
