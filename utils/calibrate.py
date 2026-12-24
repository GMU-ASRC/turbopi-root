import getpass
import os
from typing import Callable

import cv2
import cv2_enumerate_cameras as cv2ec
from PIL import Image as PILImage
from numpy.typing import NDArray

from textual import on
from textual.app import App, ComposeResult
from textual.containers import Container, HorizontalGroup, VerticalGroup, Center
from textual.validation import Number
from textual.reactive import reactive
from textual.widget import Widget
from textual.widgets import (
    Button,
    Input,
    Label,
    Select,
    Footer,
    Header,
    TabPane,
    TabbedContent,
    Static,
    Rule,
)
from textual_image.widget import Image

import yaml

import fake_rasadapter

"""
TODO:
    [x] Adjust order of tabs to be: [Masks, Focus]
        [x] Set default active tab to 'Masks'
    [x] Adjust export to match pre-defined schema
    [x] Import config info on startup (default if none exists)
    [x] Move servo config from focus to masks
        - to make camera focus ephemeral
    [x] Actually move the robot camera servos
    [x] Add individual save button for
        - [x] color threshold
        - [x] servo config
    [x] Set ctrl+s to 'save all' (instead of just 'save config')
    [x] Wired up lab config values
    [ ] Add (add mask) button
"""

TARGET_FPS = 60
SERVOS = fake_rasadapter.servos
CONFIG_DIR = "/home/pi/.config" if getpass.getuser() == "pi" else "."
BOARD_CFG_PATH = f"{CONFIG_DIR}/board_config.yaml"
THRESHOLD_CFG_PATH = f"{CONFIG_DIR}/color_thresholds.yaml"


class ScrollableInput(Input):
    def __init__(
        self,
        value: float = 0.0,
        range_min: float = 0.0,
        range_max: float = 1.0,
        placeholder="num",
        type="number",
        id=None,
        int_cast=False,
        delta: float | None = None,
        on_change_callback: Callable[[float], None] | None = None,
        **kwargs,
    ):
        super().__init__(
            value=f"{value:.2f}" if not int_cast else f"{int(value)}",
            placeholder=placeholder,
            type=type,
            id=id,
            validators=[Number(minimum=range_min, maximum=range_max)],
            **kwargs,
        )

        self.range_min = min(range_min, range_max)
        self.range_max = max(range_min, range_max)
        self.delta = delta if delta else 0.01 * (self.range_max - self.range_min)
        self.on_change_callback = on_change_callback
        self.int_cast = int_cast

    def on_mouse_scroll_up(self):
        new_val = min(self.range_max, float(self.value) + self.delta)
        if self.on_change_callback is not None:
            self.on_change_callback(new_val)
        self.value = f"{new_val:.2f}" if not self.int_cast else f"{int(new_val)}"

    def on_mouse_scroll_down(self):
        new_val = max(self.range_min, float(self.value) - self.delta)
        if self.on_change_callback is not None:
            self.on_change_callback(new_val)
        self.value = f"{new_val:.2f}" if not self.int_cast else f"{int(new_val)}"


class CameraFocus(Widget):
    SRC_SELECT_ID = "src-select"
    ADJUSTER_ID = "adjuster"
    SERVO1_ID = "servo1"
    SERVO2_ID = "servo2"

    threshold = reactive(0.21)
    HIGHLIGHT_COLOR = (0, 255, 0)
    ADJ_MOUSE_DELTA = 0.01

    PREVIEW_HEIGHT = 200
    PREVIEW_ASPECT_RATIO = 4 / 3

    def __init__(self, update_cam: Callable[[int], None], **kwargs):
        super().__init__(**kwargs)
        self.update_cam = update_cam
        self.frame_img = Image(id="main-frame")
        self.config = {
            "camIndex": 0,
            "threshold": 0.15,
        }

    def compose(self) -> ComposeResult:
        available_cams = cv2ec.enumerate_cameras()
        cam_options = [(f"[{cam.index}] {cam.name}", cam.index) for cam in available_cams]
        cam_indices = [c[1] for c in cam_options]

        # NOTE(mabay): this is just a hack for now
        assert 200 in cam_indices
        self.cam_index = 200
        self.threshold = 0.15
        if self.cam_index == 0:
            self.cam_index = cam_indices[0]
        elif self.cam_index not in cam_indices:
            msg = f"Unknown camera index selected: {self.cam_index}"
            raise ValueError(msg)

        self.update_cam(self.cam_index)

        yield VerticalGroup(
            self.frame_img,
            HorizontalGroup(
                Select(
                    cam_options,
                    value=self.cam_index,
                    prompt="Camera Source",
                    id=self.SRC_SELECT_ID,
                ),
                ScrollableInput(
                    value=self.threshold,
                    id=self.ADJUSTER_ID,
                ),
            ),
            id="container",
        )

    def frame_update(self, frame):
        """Apply focus peaking algorithm"""
        # Downscale original frame
        fh, fw = frame.shape[:2]
        small_frame = cv2.resize(
            frame,
            (int(self.PREVIEW_ASPECT_RATIO * self.PREVIEW_HEIGHT), self.PREVIEW_HEIGHT),
            interpolation=cv2.INTER_NEAREST,
        )

        # Grayscale
        gray = cv2.cvtColor(small_frame, cv2.COLOR_BGR2GRAY)

        # TODO(mabay): Not sure if blur is needed here
        # gauss_blur = ski.filters.gaussian(gray, sigma=0.4)

        gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
        edges = cv2.magnitude(gx, gy)

        # Threshold
        mask = edges > (self.threshold * edges.max())

        # Apply to highlight to edges on the small frame
        hr, hg, hb = self.HIGHLIGHT_COLOR
        small_frame[mask, 0] = hr
        small_frame[mask, 1] = hg
        small_frame[mask, 2] = hb

        # Upscale frame back to the original size
        resized_out = cv2.resize(
            small_frame, (int(self.PREVIEW_ASPECT_RATIO * fh), fh), interpolation=cv2.INTER_NEAREST
        )
        self.frame_img.image = PILImage.fromarray(cv2.cvtColor(resized_out, cv2.COLOR_BGR2RGB))

    @on(Select.Changed)
    def select_changed(self, event: Select.Changed) -> None:
        select = event.select
        if select.id == self.SRC_SELECT_ID:
            self.cam_index = int(select.value) if select.value else 0
            self.update_cam(self.cam_index)

    @on(Input.Changed)
    def input_changed(self, event: Input.Changed) -> None:
        input_val = float(event.input.value)
        match event.input.id:
            case self.ADJUSTER_ID:
                self.threshold = input_val
            case self.SERVO1_ID:
                self.servo1 = input_val
            case self.SERVO2_ID:
                self.servo2 = input_val

    def watch_threshold(self, new_threshold) -> None:
        if not self.is_mounted:
            return
        self.query_one(f"#{self.ADJUSTER_ID}").value = f"{new_threshold:.2f}"
        self.config["threshold"] = new_threshold


class CameraExposure(Widget):
    SRC_SELECT_ID = "src-select"
    ADJUSTER_ID = "adjuster"
    SERVO1_ID = "servo1"
    SERVO2_ID = "servo2"

    exposure = reactive(150)
    HIGHLIGHT_COLOR = (0, 255, 0)
    ADJ_MOUSE_DELTA = 0.01

    PREVIEW_HEIGHT = 200
    PREVIEW_ASPECT_RATIO = 4 / 3

    def __init__(self, change_exposure: Callable[[int], None], **kwargs):
        super().__init__(**kwargs)
        self.change_exposure = change_exposure
        self.frame_img = Image(id="main-frame")
        self.config = {
            "camIndex": 0,
            "threshold": 0.15,
        }

    def compose(self) -> ComposeResult:
        self.exposure = 150
        yield VerticalGroup(
            self.frame_img,
            ScrollableInput(
                value=self.exposure,
                id=self.ADJUSTER_ID,
                delta=5,
                range_min=10,
                range_max=10000,
                int_cast=True,
            ),
            id="container",
        )

    def frame_update(self, frame):
        """Apply focus peaking algorithm"""
        # Downscale original frame
        fh, fw = frame.shape[:2]
        small_frame = cv2.resize(
            frame,
            (int(self.PREVIEW_ASPECT_RATIO * self.PREVIEW_HEIGHT), self.PREVIEW_HEIGHT),
            interpolation=cv2.INTER_NEAREST,
        )
        self.frame_img.image = PILImage.fromarray(cv2.cvtColor(small_frame, cv2.COLOR_BGR2RGB))

    @on(Input.Changed)
    def input_changed(self, event: Input.Changed) -> None:
        input_val = float(event.input.value)
        match event.input.id:
            case self.ADJUSTER_ID:
                self.exposure = input_val

    def watch_exposure(self, new_exposure) -> None:
        if not self.is_mounted:
            return
        self.query_one(f"#{self.ADJUSTER_ID}").value = f"{new_exposure:.2f}"
        self.change_exposure(new_exposure)



Pair = tuple[int, int]
Triple = tuple[int, int, int]


def make_range(L: Pair, A: Pair, B: Pair) -> dict[str, Triple]:
    return {
        "min": [L[0], A[0], B[0]],
        "max": [L[1], A[1], B[1]],
    }


class MaskConfig(Widget):
    values: reactive[list[int]] = reactive([0] * 6)

    def __init__(self, initial_values: list[Pair], **kwargs) -> None:
        super().__init__(**kwargs)
        assert len(initial_values) == 3
        self.values = [el for p in initial_values for el in p]
        assert len(self.values) == 6

    def change_callback(self, new_val, index):
        self.values[index] = new_val

    def values_in_minmax_triples(self):
        mins, maxs = [], []
        for i, v in enumerate(self.values):
            if i % 2 == 0:
                mins.append(int(v))
            else:
                maxs.append(int(v))
        return [mins, maxs]

    def set_values(self, pairs: list[Pair]) -> None:
        self.values = [el for p in pairs for el in p]
        for inp, v in zip(self.scrollable_inputs, self.values):
            inp.value = str(int(v))

    def compose(self):
        def make_input(index) -> ScrollableInput:
            return ScrollableInput(
                value=self.values[index],
                classes="in_range",
                range_min=0,
                range_max=255,
                int_cast=True,
                on_change_callback=lambda new_val: self.change_callback(new_val, index),
            )

        self.scrollable_inputs = [make_input(i) for i in range(6)]
        yield VerticalGroup(
            HorizontalGroup(
                Static("L"),
                self.scrollable_inputs[0],
                self.scrollable_inputs[1],
                classes="range_group",
            ),
            HorizontalGroup(
                Label("A"),
                self.scrollable_inputs[2],
                self.scrollable_inputs[3],
                classes="range_group",
            ),
            HorizontalGroup(
                Label("B"),
                self.scrollable_inputs[4],
                self.scrollable_inputs[5],
                classes="range_group",
            ),
        )


class ServoInfo:
    def __init__(self, name: str, index: int, center_pulse: int = 1500) -> None:
        self.name = name
        self.index = index

        assert index < len(SERVOS)
        self.i2c_servo = SERVOS[index]
        self.i2c_servo.set_pulse(center_pulse)

    @property
    def center_pulse(self):
        return self.i2c_servo.pulse

    @property
    def center_deg(self):
        return self.i2c_servo.deg


class CameraMask(Widget):
    PREVIEW_HEIGHT = 150
    PREVIEW_ASPECT_RATIO = 4 / 3

    def __init__(self, update_cam: Callable[[int], None], **kwargs):
        super().__init__(**kwargs)
        self.update_cam = update_cam
        self.orig_img = Image(id="orig-frame")
        self.masked_img = Image(id="masked-frame")
        self.lab_data = {}
        self.servos: list[ServoInfo] = [
            ServoInfo("horizontal", 0),
            ServoInfo("vertical", 1),
        ]

    def compose(self):
        self.import_configs()
        self.target_color = next(iter(self.lab_data))
        self.mask_config = MaskConfig(self.pairs_for(self.target_color))
        self.target_color = "green"
        self.mask_options = [(m, i) for (i, m) in enumerate(self.lab_data.keys())]
        self.mask_select = Select(
            self.mask_options, value=self.mask_options[0][1], allow_blank=False,
            id="mask-select"
        )

        def move_servo(deg: int, idx: int):
            self.servos[idx].i2c_servo.set_deg(deg)

        yield Container(
            HorizontalGroup(self.orig_img, self.masked_img, id="img-hgroup"),
            Rule(),
            HorizontalGroup(
                VerticalGroup(
                    HorizontalGroup(
                        Label(
                            f"{self.servos[0].name} ({self.servos[0].index})", classes="servo-label"
                        ),
                        ScrollableInput(
                            value=self.servos[0].center_deg,
                            range_min=0,
                            range_max=180,
                            int_cast=True,
                            classes="servo-input",
                            on_change_callback=lambda deg: move_servo(deg, 0),
                        ),
                    ),
                    HorizontalGroup(
                        Label(
                            f"{self.servos[1].name} ({self.servos[1].index})", classes="servo-label"
                        ),
                        ScrollableInput(
                            value=self.servos[1].center_deg,
                            range_min=0,
                            range_max=180,
                            int_cast=True,
                            classes="servo-input",
                            on_change_callback=lambda deg: move_servo(deg, 1),
                        ),
                    ),
                    Center(Button("Save", id="servo-save", classes="save-btn")),
                    id="servo-section",
                ),
                VerticalGroup(
                    self.mask_select,
                    self.mask_config,
                    Center(Button("Save", id="mask-save", classes="save-btn")),
                    id="mask_settings",
                ),
                id="nonimg-group",
            ),
            id="container",
        )

    def import_configs(self):
        board_config, threshold_config = {}, {}

        import pathlib as pl

        # default_board_cfg = pl.Path(__file__).parent.resolve() / "board_config.default.yaml"
        # default_threshold_cfg = pl.Path(__file__).parent.resolve() / "color_thresholds.default.yaml"
        default_board_cfg = pl.Path(CONFIG_DIR) / "board_config.default.yaml"
        default_threshold_cfg = pl.Path(CONFIG_DIR) / "color_thresholds.default.yaml"

        board_cfg_path = BOARD_CFG_PATH if os.path.exists(BOARD_CFG_PATH) else default_board_cfg
        threshold_cfg_path = (
            THRESHOLD_CFG_PATH if os.path.exists(THRESHOLD_CFG_PATH) else default_threshold_cfg
        )
        with open(board_cfg_path, "r") as f:
            board_config = yaml.load(f, Loader=yaml.Loader)

        with open(threshold_cfg_path, "r") as f:
            threshold_config = yaml.load(f, Loader=yaml.Loader)

        # NOTE(mabay): Check if config is empty in case of an empty file
        if len(board_config) > 0:
            self.servos = [
                ServoInfo(name, s["index"], s["center_pulse"])
                for name, s in board_config["servos"].items()
            ]
        else:
            # NOTE(mabay): If nothing useful exists, throw an error
            msg = f"{board_cfg_path} does not exist."
            raise FileNotFoundError(msg)

        if len(threshold_config) > 0:
            self.lab_data = threshold_config
        else:
            msg = f"{board_cfg_path} does not exist."
            raise FileNotFoundError(msg)

    def export_servo_config(self, first=False):
        with open(BOARD_CFG_PATH, "w") as f:
            yaml.dump(
                {
                    "servos": {
                        s.name: {
                            "index": s.index,
                            "center_pulse": s.center_pulse,
                        }
                        for s in self.servos
                    }
                },
                f,
                indent=4,
            )

        self.notify(f"Servo config {'created' if first else 'saved'}", title="Config")

    def export_color_config(self, first=False):
        with open(THRESHOLD_CFG_PATH, "w") as f:
            yaml.dump(self.lab_data, f, indent=4)

        self.notify(f"Threshold config {'created' if first else 'saved'}", title="Config")

    def on_button_pressed(self, event: Button.Pressed) -> None:
        if event.button.id == "mask-save":
            self.export_color_config()
        elif event.button.id == "servo-save":
            self.export_servo_config()

    def pairs_for(self, color: str) -> list[Pair]:
        c = self.lab_data[color]
        return list(zip(c["min"], c["max"]))

    @on(Select.Changed)
    def color_changed(self, event: Select.Changed) -> None:
        self.target_color = self.mask_options[event.value][0]
        self.mask_config.set_values(self.pairs_for(self.target_color))

    def frame_update(self, frame):
        # Update lab_data
        min_thres, max_thres = self.mask_config.values_in_minmax_triples()
        self.lab_data[self.target_color] = {"min": min_thres, "max": max_thres}

        fh, _ = frame.shape[:2]
        preview_size = (int(self.PREVIEW_ASPECT_RATIO * fh), fh)
        resized_frame = cv2.resize(frame, preview_size, interpolation=cv2.INTER_NEAREST)
        resized_clean = resized_frame.copy()
        resized_clean = cv2.GaussianBlur(resized_clean, (3, 3), 3)

        # Convert to LAB space
        resized_clean = cv2.cvtColor(resized_clean, cv2.COLOR_BGR2LAB)

        # run "black-white" detection
        detection_image = cv2.inRange(resized_clean, tuple(min_thres), tuple(max_thres))
        self.orig_img.image = PILImage.fromarray(cv2.cvtColor(resized_frame, cv2.COLOR_BGR2RGB))
        self.masked_img.image = PILImage.fromarray(
            cv2.cvtColor(detection_image, cv2.COLOR_GRAY2BGR)
        )


class Calibration(App):
    CSS_PATH = "calibrate.tcss"
    BINDINGS = [
        ("ctrl+s", "save_all_config", "Save All"),
    ]

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.cam = None

    def action_save_all_config(self):
        self.camera_mask.export_color_config()
        self.camera_mask.export_servo_config()

    def on_mount(self):
        # self.tc.active = "mask-tab"
        self.set_interval(1 / TARGET_FPS, self.tick)

    def on_unmount(self):
        if self.cam:
            self.cam.release()

    def tick(self):
        ret, frame = self.cam.read()
        if not ret:
            return

        # TODO(mabay): Find a better way to ensure that only one of these updates
        # function is triggered.
        match self.tc.active:
            case "mask-tab":
                self.camera_mask.frame_update(frame)
            case "focus-tab":
                self.camera_focus.frame_update(frame)
            case "exposure-tab":
                self.camera_exposure.frame_update(frame)

    def update_camera(self, cam_index: int) -> None:
        self.cam.release()
        self.cam = cv2.VideoCapture(cam_index)

    def change_exposure(self, exposure: int) -> None:
        self.cam.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        self.cam.set(cv2.CAP_PROP_EXPOSURE, exposure)

    def compose(self) -> ComposeResult:
        # NOTE(mabay): Ensure that the save dir exists because importing and
        # exporting rely on it
        os.makedirs(CONFIG_DIR, exist_ok=True)

        self.cam = cv2.VideoCapture(0)
        self.camera_focus = CameraFocus(self.update_camera)
        self.camera_mask = CameraMask(self.update_camera)
        self.camera_exposure = CameraExposure(self.change_exposure)

        yield Header()
        self.tc = TabbedContent(id="tabs-container")
        with self.tc:
            with TabPane("Masks", id="mask-tab"):
                yield self.camera_mask
            with TabPane("Focus", id="focus-tab"):
                yield self.camera_focus
            with TabPane("Exposure", id="exposure-tab"):
                yield self.camera_exposure

        yield Footer()


if __name__ == "__main__":
    Calibration().run()
