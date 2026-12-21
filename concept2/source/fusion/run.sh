#!/bin/bash
# usage: run.sh part.py [ro]
D=$(dirname "$0"); S=$D/..
python3 -I -c "
import json,sys
src=open('$D/lib.py').read()+'\n'+open(sys.argv[1]).read()
o={'script':src}
if len(sys.argv)>2: o['readOnly']=True
print(json.dumps({'featureType':'script','object':o}))" "$1" $2 > $D/_req.json && python3 -I $S/scripts/fmcp.py call fusion_mcp_execute $D/_req.json
