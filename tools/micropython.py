import json
import math
import os
import time

PREVIEW_ENABLE = True
EXPOSURE_US = 300
ANALOG_GAIN = 1.0

RECORDING_ENABLE = True
RECORDING_DIR = "/data/app/records/sc132gs_recordings"
RECORDING_FPS = 10
RECORDING_BITRATE_KBPS = 8000
RECORDING_QUEUE_FRAMES = 6
RECORDING_FRAME_BYTES = 256 * 1024

DETECTION_COLOR_THRESHOLDS = {
    "green": ((56, 96, -83, -43, 7, 47),),
    "red": ((15, 100, 20, 127, 0, 127),),
    "blue":  ((50, 80, -20, 10, -70, 10),),
}
DETECTION_LIGHT_COLORS = ("green")
DETECTION_ARMOR_COLORS = ("red", "blue")

COLOR_SAMPLE_LABEL = "green"
COLOR_SAMPLE_APPLY_TO_DETECTION = False

DETECTOR_CONFIG = {
    "workspace.max_candidates": 256,     # Overflow is an error; no silent truncation.
    "color.min_chroma": 10.0,            # sqrt(a*a+b*b); white highlights are not color proof.
    "light.min_area": 3,
    "light.far_area_threshold": 30,
    "light.far_size_px": 8,
    "light.search_step": 2,              # Native find_blobs seed stride; ROI scans use 1.
    "light.merge_margin_px": 2,          # Merge nearby green fragments; 0 disables merging.
    "light.body_l_margin": 15,          # Expand color seeds to the illuminated lamp body.
    "light.body_ab_margin": 20,
    "light.body_neutral_chroma": 8,      # Include the desaturated / white lamp core.
    "light.body_min_green_fraction": 0.02,
    "light.confirm_frames": 2,
    "light.far_confirm_frames": 3,
    "light.far_jump_k": 1.5,
    "light.far_jump_min_px": 6,
    "light.deadband_px": 2,
    "light.min_fill": 0.5,
    "light.min_circularity": 0.45,         # All lamp sizes; corrected axis ratio and disk-fill similarity.
    "light.circularity_weight": 5.0,     # Linear shape bonus after the circularity gate.
    "light.aspect_min": 0.7,
    "light.aspect_max": 1.4,
    "light.max_area_fraction": 0.25,
    "armor.length_floor": 2,
    "armor.area_floor": 2,
    "armor.length_min_k": 0.2,
    "armor.length_max_k": 8.0,
    "armor.tiny_px": 8.0,
    "armor.aspect_min": 2.0,
    "armor.fill_min": 0.5,
    "armor.flat_deg": 12.0,
    "armor.parallel_deg": 15.0,
    "armor.thickness_ratio": 0.3,
    "armor.length_ratio": 0.4,
    "armor.overlap": 0.4,
    "armor.gap_max_k": 10.0,
    "armor.diagonal_min_sin": 0.30,
    "armor.border_penalty": 0.0,
    "armor.window_width_k": 4.0,
    "armor.window_height_k": 3.0,
    "armor.window_gap_k": 0.0,
    "armor.span_min_k": 0.2,
    "armor.span_max_k": 12.0,
    "armor.plate_up_lo_pct": 0,
    "armor.plate_up_hi_pct": 1200,
    "armor.plate_offx_pct": 600,
    "armor.association_k": 0.6,
    "armor.association_min_px": 4.0,
    "armor.track_hold": 2,
    "armor.confirm_frames": 2,
    "armor.max_lab_distance": 25.0,      # Maximum Lab distance between the two bars.
    "armor.max_gap_color_fraction": 0.4, # At most 3 of 9 gap samples may match the bar color.
    "track.association_k": 1.5,
    "track.association_min_px": 6.0,
    "track.min_size_ratio": 0.5,
    "track.min_color_ratio": 0.35,       # Current / previous color-quality similarity.
    "track.max_lab_distance": 30.0,
    "track.validation_interval": 8,
    "track.quality_drop_ratio": 0.65,
    "track.velocity_alpha": 0.5,
    "track.prediction_max_ms": 50,
    "roi.min_width": 24,
    "roi.min_height": 64,
    "roi.size_k": 2.6,
    "roi.margin": 12.0,
    "roi.grow_per_miss": 0.5,
    "roi.full_area_fraction": 0.75,
    "roi.reset_after_misses": 3,
    "roi.full_scan_interval": 0,
    "roi.max_gap": 250,                  # Real receive-time interval, in milliseconds.
}


def capture_color_frame(sensor, timeout_ms=1000):
    return sensor.snapshot(timeout=timeout_ms, auto_reboot=False)

class ColorSampler:
    """Bounded multi-frame Lab statistics from the unannotated RGB565 image."""

    def __init__(self):
        self.touch = None
        self.corner = None
        self.roi = None
        self.result = None
        self.samples = 0

    def start(self, interactive=True):
        if interactive and self.roi is None and self.touch is None:
            print("[COLOR] Waiting for a configured COLOR_ROI; preview/capture continues")
        print("[COLOR] Sampling %dx%d ISP output with fixed exposure/gain; white balance: %s" %
              (output_size() + (white_balance_mode(),)))

    def select(self, roi):
        self.roi = tuple(roi)
        self.corner = None
        self.result = None
        self.samples = 0
        self.sums = [0.0, 0.0, 0.0]
        self.second_moments = [0.0, 0.0, 0.0]
        self.low = [100, 127, 127]
        self.high = [0, -128, -128]
        print("[COLOR] roi=%s; collecting %d live frames; keep the target inside the box" %
              (self.roi, COLOR_SAMPLE_FRAMES))

    def select_point(self, x, y):
        frame_width, frame_height = output_size()
        point = (max(0, min(frame_width - 1, x)), max(0, min(frame_height - 1, y)))
        if self.corner is None:
            # Cancel the old sample immediately so two regions are never mixed.
            self.roi = None
            self.result = None
            self.samples = 0
            self.corner = point
            print("[COLOR] first corner=%s; click the opposite corner" % (point,))
            return
        x0, y0 = self.corner
        width, height = abs(point[0] - x0) + 1, abs(point[1] - y0) + 1
        if width < 4 or height < 4:
            print("[COLOR] Region must be at least 4x4; click the opposite corner again")
            return
        self.select((min(x0, point[0]), min(y0, point[1]), width, height))

    def poll(self):
        if self.touch is not None:
            for point in self.touch.read(5):
                # The IDE sends DOWN/UP pairs for a click. Count each click once.
                if point.event == self.touch_down:
                    self.select_point(point.x, point.y)

    def sampling(self):
        return self.roi is not None and self.samples < COLOR_SAMPLE_FRAMES

    def process(self, frame, frame_index):
        self.poll()
        self.sample(frame, frame_index)

    def sample(self, frame, frame_index):
        if not self.sampling():
            return
        if self.samples == 0:
            self.started = time.ticks_ms()
            self.first_frame = frame_index
        histogram = frame.get_histogram(roi=self.roi)
        stats = histogram.get_statistics()
        mean = (stats.l_mean(), stats.a_mean(), stats.b_mean())
        stdev = (stats.l_stdev(), stats.a_stdev(), stats.b_stdev())
        low = histogram.get_percentile(COLOR_PERCENTILES[0])
        high = histogram.get_percentile(COLOR_PERCENTILES[1])
        lower = (low.l_value(), low.a_value(), low.b_value())
        upper = (high.l_value(), high.a_value(), high.b_value())
        for channel in range(3):
            self.sums[channel] += mean[channel]
            # Equal-size ROIs: E[x^2] = variance + mean^2 includes between-frame drift.
            self.second_moments[channel] += stdev[channel] ** 2 + mean[channel] ** 2
            self.low[channel] = min(self.low[channel], lower[channel])
            self.high[channel] = max(self.high[channel], upper[channel])
        self.samples += 1
        if self.samples == COLOR_SAMPLE_FRAMES:
            self.finish(frame_index)

    def finish(self, frame_index):
        import json

        mean = [value / self.samples for value in self.sums]
        stdev = [max(0.0, self.second_moments[i] / self.samples - mean[i] ** 2) ** 0.5
                 for i in range(3)]
        threshold = []
        for i, (minimum, maximum) in enumerate(((0, 100), (-128, 127), (-128, 127))):
            threshold.extend((max(minimum, self.low[i] - COLOR_THRESHOLD_MARGIN[i]),
                              min(maximum, self.high[i] + COLOR_THRESHOLD_MARGIN[i])))
        self.result = {
            "version": 1, "kind": "roi_color_feature", "sensor": "SC132GS",
            "sensor_mode": "vga" if USE_VGA_MODE else "full", "frame_size": output_size(),
            "sensor_size": sensor_size(),
            "pixel_format": "RGB565", "color_space": "CanMV Lab",
            "color_label": COLOR_SAMPLE_LABEL,
            "roi": self.roi, "sample_frames": self.samples,
            "sample_pixels": self.samples * self.roi[2] * self.roi[3],
            "first_frame": self.first_frame, "last_frame": frame_index,
            "elapsed_ms": time.ticks_diff(time.ticks_ms(), self.started),
            "requested_exposure_us": EXPOSURE_US, "requested_analog_gain": ANALOG_GAIN,
            "white_balance": white_balance_mode(),
            "lab_mean": mean, "lab_stdev": stdev,
            "percentiles": COLOR_PERCENTILES,
            "percentile_envelope_low": self.low, "percentile_envelope_high": self.high,
            "threshold_margin": COLOR_THRESHOLD_MARGIN, "lab_threshold": threshold,
        }
        print("[COLOR] complete: roi=%s frames=%d Lab mean=%s stdev=%s" %
              (self.roi, self.samples, mean, stdev))
        print("COLOR_THRESHOLD = %s  # (L_min, L_max, a_min, a_max, b_min, b_max)" %
              (tuple(threshold),))
        print("DETECTION_COLOR_THRESHOLDS[%r] = (%r,)" %
              (COLOR_SAMPLE_LABEL, tuple(threshold)))
        print("[COLOR] result_json=%s" % json.dumps(self.result))
        if COLOR_RESULT_PATH:
            try:
                with open(COLOR_RESULT_PATH, "w") as output:
                    json.dump(self.result, output)
                print("[COLOR] saved: %s" % COLOR_RESULT_PATH)
            except OSError as error:
                print("[COLOR] Save failed: %s; use result_json from the console" % error)

    def draw(self, frame, interactive=True):
        if self.corner is not None:
            frame.draw_cross(self.corner[0], self.corner[1], color=(255, 255, 0))
            text = "Click the opposite corner"
        elif self.roi is not None:
            color = (255, 255, 255) if self.result is not None else (255, 255, 0)
            frame.draw_rectangle(self.roi, color=color, thickness=2)
            frame.draw_string_advanced(self.roi[0] + 2, self.roi[1] + 2, 14, "取色选区", color=color)
            if self.result is not None:
                text = "Lab mean: %.1f %.1f %.1f" % tuple(self.result["lab_mean"])
                if interactive:
                    text += "; click twice to resample"
            else:
                text = "Color sample: %d/%d" % (self.samples, COLOR_SAMPLE_FRAMES)
        elif self.touch is not None:
            text = "Color sample: click two opposite corners"
        else:
            return
        frame.draw_string_advanced(8, 8, 16, text, color=(255, 255, 255))

    def deinit(self):
        if self.roi is not None and self.samples < COLOR_SAMPLE_FRAMES:
            print("[COLOR] Incomplete sample: %d/%d frames; no result saved" %
                  (self.samples, COLOR_SAMPLE_FRAMES))
        if self.touch is not None:
            self.touch.deinit()
