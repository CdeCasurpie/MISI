#!/bin/sh
set -eu

python=${1:-.venv/bin/python}
command -v ffmpeg >/dev/null || { echo 'Se necesita FFmpeg para grabar la demo.' >&2; exit 1; }
frames=$(mktemp -d "${TMPDIR:-/tmp}/misi-video.XXXXXXXX")
trap 'rm -rf -- "$frames"' EXIT
trap 'exit 1' HUP INT TERM

# Keep capture separate from the desktop application and its normal controls.
"$python" - "$frames" <<'PY'
import sys
from lab.viewer import Viewer

viewer = Viewer(auto="scenarios/z5_borde.yaml", shots=[i / 30 for i in range(1, 271)],
                outdir=sys.argv[1], width=960, height=540)
viewer.show.update(hud=False, phases=False, targets=False, skeleton=False)
viewer.cam_dist = 1.9
viewer.run()
PY

set -- "$frames"/view_*.png
if [ "$#" -ne 270 ]; then
    echo "La captura terminó antes de completar el escenario ($# de 270 fotogramas)." >&2
    exit 1
fi

ffmpeg -hide_banner -loglevel error -framerate 30 -pattern_type glob -i "$frames/view_*.png" \
    -c:v libx264 -preset medium -crf 24 -pix_fmt yuv420p -movflags +faststart "$frames/edge-demo.mp4"
ffmpeg -hide_banner -loglevel error -ss 5.33 -i "$frames/edge-demo.mp4" \
    -frames:v 1 -q:v 3 "$frames/edge-demo.jpg"
mkdir -p site/media
mv -f -- "$frames/edge-demo.mp4" "$frames/edge-demo.jpg" site/media
printf '%s\n' 'Grabación: site/media/edge-demo.mp4'
