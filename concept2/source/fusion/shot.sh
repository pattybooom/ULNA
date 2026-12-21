#!/bin/bash
# usage: shot.sh out.png [direction] [w] [h]
D=$(dirname "$0"); S=$D/..
FMCP_IMG=$1 python3 -I $S/scripts/fmcp.py call fusion_mcp_read "{\"queryType\":\"screenshot\",\"direction\":\"${2:-iso-top-right}\",\"width\":${3:-1400},\"height\":${4:-1000},\"transparentBackground\":false}"
