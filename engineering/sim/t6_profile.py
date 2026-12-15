"""Only weight and public configuration facts are from the JAS4-1 reference."""
from pathlib import Path
import json,os
CONFIG=Path(__file__).resolve().parents[1]/"config"
JAS=json.loads((CONFIG/"jas_reference.json").read_text(encoding="utf8"))
name=os.environ.get("T6_PROFILE","J24")
if name not in ("J24","T6_2500"):raise ValueError("unknown SIL profile")
LEGACY=name=="T6_2500"
WEIGHT_KG=2500. if LEGACY else JAS["reference"]["gross_takeoff_lb"]*.45359237
MODEL_ID=604 if LEGACY else JAS["model_id"]
LIMIT=3700. if LEGACY else JAS["synthetic_only"]["limit_case_N"]

def limits(pack_mask,open_winding=0):
    # Winding identifier is one-based, 0 denotes none.
    split=bool(pack_mask&128)
    pack_mask &= ~128
    if not (0<=pack_mask<16 and 0<=open_winding<=12): raise ValueError("power input")
    ports=JAS["synthetic_only"]["split" if split else "feeds"]
    fraction=JAS["synthetic_only"]["single_winding_fraction"]
    caps=[]
    for i,pair in enumerate(ports):
        count=sum((pack_mask & (1<<domain))==0 and open_winding!=1+2*i+j
                  for j,domain in enumerate(pair))
        caps.append([0.,7000.*fraction,7000.][count])
    return caps
