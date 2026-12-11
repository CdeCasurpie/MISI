"""Record a freely controlled desktop session from the viewer's framebuffer."""
from __future__ import annotations

import argparse
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import pyray as rl
from raylib import ffi

from lab.viewer import Viewer


FPS = 30
WIDTH, HEIGHT = 960, 540
TITLE = "MISI Locomotion Lab — F8: grabar"


class Recording:
    def __init__(self, output):
        self.output = output
        self.temp = TemporaryDirectory(dir=output.parent, prefix=".misi-capture-")
        self.clip = Path(self.temp.name) / "capture.mp4"
        self.poster = Path(self.temp.name) / "capture.jpg"
        self.encoder = subprocess.Popen(
            ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "rawvideo",
             "-pixel_format", "rgba", "-video_size", f"{WIDTH}x{HEIGHT}",
             "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
             "-threads", "2", "-preset", "veryfast", "-crf", "24", "-pix_fmt",
             "yuv420p", "-movflags", "+faststart", str(self.clip)],
            stdin=subprocess.PIPE,
        )
        self.start = perf_counter()
        self.frames = 0
        self.last_frame = None

    def capture(self):
        target = int((perf_counter() - self.start) * FPS) + 1
        count = target - self.frames
        if count <= 0:
            return
        image = rl.load_image_from_screen()
        try:
            if (image.width, image.height) != (WIDTH, HEIGHT):
                rl.image_resize(ffi.addressof(image), WIDTH, HEIGHT)
            data = bytes(ffi.buffer(image.data, WIDTH * HEIGHT * 4))
        finally:
            rl.unload_image(image)
        # Preserve elapsed time when the viewer cannot draw at 30 FPS.
        for _ in range(count - 1):
            self.encoder.stdin.write(self.last_frame or data)
        self.encoder.stdin.write(data)
        self.last_frame = data
        self.frames = target

    def finish(self):
        try:
            try:
                self.encoder.stdin.close()
            except BrokenPipeError:
                pass
            if self.encoder.wait():
                raise RuntimeError("FFmpeg no pudo guardar la grabación")
            if not self.frames:
                return
            subprocess.run(
                ["ffmpeg", "-hide_banner", "-loglevel", "error", "-ss",
                 str((self.frames - 1) / (2 * FPS)), "-i", str(self.clip),
                 "-frames:v", "1", "-q:v", "3", str(self.poster)],
                check=True,
            )
            self.clip.replace(self.output)
            self.poster.replace(self.output.with_suffix(".jpg"))
            print(f"Grabación guardada: {self.output} ({self.frames / FPS:.1f} s)", flush=True)
        finally:
            self.temp.cleanup()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("site/media/edge-demo.mp4"))
    parser.add_argument("--zone", type=int, help="Índice de aparición (por defecto, el borde)")
    args = parser.parse_args()
    if not shutil.which("ffmpeg"):
        parser.error("se necesita FFmpeg para grabar")
    if args.output.suffix != ".mp4":
        parser.error("--output debe terminar en .mp4")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    viewer = Viewer(width=WIDTH, height=HEIGHT)
    viewer.spawn(viewer.zone_names.index("Z5_borde") if args.zone is None else args.zone)
    viewer.cam_dist = 1.9
    viewer.show.update(hud=False, phases=False, targets=False, skeleton=False)
    rl.set_window_title(TITLE)
    print("F8: iniciar/detener grabación. Esc: cerrar y guardar si estás grabando.", flush=True)

    recording = None
    end_drawing = rl.end_drawing

    def stop():
        nonlocal recording
        if recording is not None:
            take, recording = recording, None
            take.finish()

    def draw_and_capture():
        nonlocal recording
        toggle = rl.is_key_pressed(rl.KEY_F8)
        end_drawing()
        if toggle:
            if recording is None:
                recording = Recording(args.output)
                rl.set_window_title("MISI Locomotion Lab — GRABANDO · F8: guardar")
                print("Grabando… Pulsa F8 para guardar.", flush=True)
            else:
                stop()
                rl.set_window_title(TITLE)
        if recording is not None:
            recording.capture()

    # This launcher captures the rendered frame without changing the viewer or tick loop.
    rl.end_drawing = draw_and_capture
    try:
        viewer.run()
    finally:
        rl.end_drawing = end_drawing
        stop()
        if rl.is_window_ready():
            rl.close_window()


if __name__ == "__main__":
    main()
