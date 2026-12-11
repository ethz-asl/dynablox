#!/bin/bash
# Fetch ONE DOALS sequence (bag + indices.csv) without downloading the whole scene zip.
#
# The original host (robotics.ethz.ch/~asl-datasets) used by dynablox_ros/scripts/download_doals_data.sh
# no longer answers; the DOALS data moved to the ETH Research Collection
# (doi:10.3929/ethz-c-000788171). Each scene zip is 7.5-10 GB with two sequences; this script reads the
# zip central directory via HTTP range requests, downloads only the deflate stream of the wanted members
# (in parallel chunks, resumable), inflates them locally and checks the CRC.
#
# Usage: docker/fetch_doals_sequence.sh <target_dir> <scene> <seq>   e.g.  ~/data/DOALS hauptgebaeude 1
# Result: <target_dir>/<scene>/sequence_<seq>/{bag.bag,indices.csv}   (needs python3 + curl)
# Sizes (compressed download / bag): hauptgebaeude 1: 3.1/6.8 GB, 2: 4.3/9.4 GB; shopville 1: 2.9/6.7 GB,
#   2: 5.5/12.5 GB; niederdorf 1: 5.0/11.1 GB, 2: 4.8/10.5 GB; station 1: 5.3/12.7 GB, 2: 4.6/11.1 GB.
set -euo pipefail
DST=$1; SCENE=$2; SEQ=$3; NPARTS=${NPARTS:-6}
declare -A ID=( [hauptgebaeude]=71c3fdb6-1260-4994-a591-f8d0ddd066e9 [niederdorf]=1f5bd1fd-a71e-4c72-9f5b-16a50af93b94
                [shopville]=82f817af-a72b-4fd5-864f-3faebf56c00d [station]=9b61a683-ecfb-4d89-b724-a2917609abd9 )
URL=https://www.research-collection.ethz.ch/server/api/core/bitstreams/${ID[$SCENE]}/content
OUTD=$DST/$SCENE/sequence_$SEQ; TMP=$OUTD/.download; mkdir -p "$TMP"

PYLIB='
import io, sys, zipfile, struct, urllib.request
class H(io.RawIOBase):
    def __init__(s, u):
        s.u = u; s.p = 0
        with urllib.request.urlopen(urllib.request.Request(u, headers={"Range": "bytes=0-0"})) as r:
            s.n = int(r.headers["Content-Range"].split("/")[-1])
    def seekable(s): return True
    def readable(s): return True
    def tell(s): return s.p
    def seek(s, o, w=0):
        s.p = o if w == 0 else (s.p + o if w == 1 else s.n + o); return s.p
    def readinto(s, b):
        if s.p >= s.n or len(b) == 0: return 0
        e = min(s.p + len(b), s.n) - 1
        with urllib.request.urlopen(urllib.request.Request(s.u, headers={"Range": f"bytes={s.p}-{e}"})) as r: d = r.read()
        b[:len(d)] = d; s.p += len(d); return len(d)
'
# Print "<member> <data_start> <data_end> <crc> <size>" for bag + indices of the sequence.
python3 -I -c "$PYLIB
h = H(sys.argv[1]); z = zipfile.ZipFile(io.BufferedReader(h, 1 << 16))
for i in z.infolist():
    if i.filename.startswith(sys.argv[2] + '/') and (i.filename.endswith('.bag') or i.filename.endswith('indices.csv')):
        h.seek(i.header_offset); hd = h.read(30); n, m = struct.unpack('<HH', hd[26:30])
        s = i.header_offset + 30 + n + m
        assert i.compress_type == 8
        print(i.filename, s, s + i.compress_size - 1, i.CRC, i.file_size)
" "$URL" "$SCENE/sequence_$SEQ" > "$TMP/members.txt"
cat "$TMP/members.txt"

fetch_range() {  # URL START END OUT (resumable)
  local n=$(( $3 - $2 + 1 )); touch "$4"
  for t in $(seq 1 50); do
    local have=$(stat -c %s "$4"); [ "$have" -ge "$n" ] && return 0
    curl -sS -L --retry 5 -r $(( $2 + have ))-$3 "$1" >> "$4" || echo "curl error (try $t), resuming"
  done; return 1
}

while read -r member s e crc size; do
  base=$(basename "$member"); [[ $base == *.bag ]] && out=bag.bag || out=indices.csv
  if [ -f "$OUTD/$out" ] && [ "$(stat -c %s "$OUTD/$out")" = "$size" ]; then echo "have $out"; continue; fi
  L=$(( e - s + 1 )); P=$(( (L + NPARTS - 1) / NPARTS )); pids=()
  for k in $(seq 0 $((NPARTS - 1))); do
    a=$(( s + k * P )); b=$(( s + (k + 1) * P - 1 )); [ $b -gt $e ] && b=$e
    fetch_range "$URL" $a $b "$TMP/$out.part$k" & pids+=($!)
  done
  for p in "${pids[@]}"; do wait $p; done
  echo "inflating $member -> $OUTD/$out"
  cat $(for k in $(seq 0 $((NPARTS - 1))); do echo "$TMP/$out.part$k"; done) | python3 -I -c '
import sys, zlib
d = zlib.decompressobj(-15); c = 0; n = 0
with open(sys.argv[1], "wb") as g:
    while True:
        b = sys.stdin.buffer.read(16 << 20)
        if not b: break
        o = d.decompress(b); g.write(o); c = zlib.crc32(o, c); n += len(o)
    o = d.flush(); g.write(o); c = zlib.crc32(o, c); n += len(o)
ok = c == int(sys.argv[2]) and n == int(sys.argv[3]); print("size", n, "CRC", "ok" if ok else "MISMATCH"); sys.exit(0 if ok else 1)
' "$OUTD/$out" "$crc" "$size"
  rm -f "$TMP/$out".part*
done < "$TMP/members.txt"
rm -rf "$TMP"; ls -l "$OUTD"
