from __future__ import annotations

import io
import sys
import time
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PIL import Image, ImageOps

from src.stream_forwarder import StreamForwarder
from eye.eye_controller import EyeController
from eye.eye_renderer import EyeConfig, EyeRenderer


SERVICE_PERIOD_S = 1.0 / 30.0

SIZE = 240
"""Size of the generated image, the MCU will scale it to fit the LCD"""

QUALITY = 80
"""JPEG quality 1-95"""

SUBSAMPLING = 2
"""chroma subsampling: 0=4:4:4, 1=4:2:2, 2=4:2:0 (default 2).
    JPEGDEC's ESP32-S3 SIMD path needs an MCU pitch that is
    a multiple of 16, which 4:2:0 gives and 4:4:4 does not"""

TEST_IMAGE = Path(__file__).resolve().parent / "images" / "test.jpeg"
SHOW_TEST_IMAGE = False

class Streamer:
    """Generates eye jpeg, pushes jpeg over serial to the LCD's MCU"""

    def __init__(self):
        self.eye_config = EyeConfig()
        self.eye_controller = EyeController(self.eye_config)
        self.eye_renderer = EyeRenderer(SIZE, self.eye_config)
        self.display_controller = StreamForwarder()       
        self.test_frame = None

    def start(self) -> bool:
        if SHOW_TEST_IMAGE:
            self.test_frame = self._load_test_frame()
        self.eye_renderer.bake()       
        return self.display_controller.start()

    def run(self) -> None:
        last = time.perf_counter()
        while True:
            began = time.perf_counter()
            dt = min(began - last, 0.25)
            last = began

            if SHOW_TEST_IMAGE:
                frame = self.test_frame
            else:
                self.eye_controller.update(dt)
                self.eye_renderer.set_iris_colors(self.eye_controller.iris_color, self.eye_controller.striation_color)
                self.eye_renderer.set_openness(self.eye_controller.openness)
                frame = self._encode(self.eye_renderer.render())

            self.display_controller.set_frame(frame)
          
            remaining = SERVICE_PERIOD_S - (time.perf_counter() - began)
            if remaining > 0.0:
                time.sleep(remaining)

    def _load_test_frame(self) -> bytes:
        image = Image.open(TEST_IMAGE).convert("RGB")
        if image.size != (SIZE, SIZE):
            image = ImageOps.fit(image, (SIZE, SIZE), Image.LANCZOS)
        return self._encode(image)

    def _encode(self, image) -> bytes:
        buffer = io.BytesIO()
        image.save(buffer, format="JPEG", quality=QUALITY,
                   subsampling=SUBSAMPLING, optimize=False)
        return buffer.getvalue()

    def shutdown(self) -> None:
        self.display_controller.shutdown()
     


# ---------------------------------------------------------------------------
# Main Entry
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    service = Streamer()
    service.start()

    try:
        service.run()
    except KeyboardInterrupt:
        pass
    finally:
        service.shutdown()
