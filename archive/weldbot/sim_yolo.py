"""Freshness rules shared by inference worker and read-only web API."""
import math
import time


def current_packet(packet,state,max_age_s=2,now=None):
    now=time.time() if now is None else now
    try:
        age=now-float(packet['capture_time'])
        return (state.get('phase') in ('preview','capturing') and
                bool(packet.get('dataset')) and packet['dataset']==state.get('dataset') and
                math.isfinite(age) and 0<=age<=max_age_s and int(packet['frame_id'])>0)
    except (KeyError,TypeError,ValueError):return False
