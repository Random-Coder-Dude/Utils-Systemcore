import argparse
import signal
import threading
import time
import wave
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
import ntcore
import numpy as np

try:
    import hid
except ImportError:
    hid = None

try:
    import sounddevice as sd
except ImportError:
    sd = None

class TriggerMode(IntEnum):
    OFF = 0x00
    RIGID = 0x01
    PULSE = 0x02
    VIBRATION = 0x06

    @classmethod
    def parse(cls, raw: str) -> "TriggerMode":
        try:
            return cls(int(raw))
        except (ValueError, KeyError):
            return cls.OFF

class MixingType(IntEnum):
    ADD = 0
    NORMALIZE = 1
    PEAK = 2
    DUCK = 3
    MODULATE = 4

    @classmethod
    def parse(cls, raw: int) -> "MixingType":
        try:
            return cls(int(raw))
        except ValueError:
            return cls.ADD

@dataclass(frozen=True)
class TriggerState:
    mode: TriggerMode = TriggerMode.OFF
    start: int = 0
    end: int = 0
    force: int = 0

SONY_VID = 0x054C
DUALSENSE_PIDS = (0x0CE6, 0x0DF2)

def build_trigger_packet(left: TriggerState, right: TriggerState) -> bytearray:
    buf = bytearray(48)
    buf[0] = 0x02
    buf[1] = 0x04 | 0x08
    buf[2] = 0x00

    def pack_side(offset: int, t: TriggerState) -> None:
        start = max(0, min(255, t.start))
        end = max(0, min(255, t.end))
        force = max(0, min(255, t.force))

        if t.mode == TriggerMode.RIGID:
            buf[offset] = 0x01
            buf[offset + 1] = start
            buf[offset + 2] = force
        elif t.mode == TriggerMode.PULSE:
            buf[offset] = 0x02
            buf[offset + 1] = start
            buf[offset + 2] = end
            buf[offset + 3] = force
        elif t.mode == TriggerMode.VIBRATION:
            buf[offset] = 0x06
            buf[offset + 1] = start
            buf[offset + 2] = force
            buf[offset + 3] = end
        else:
            buf[offset] = 0x00

    pack_side(11, right)
    pack_side(22, left)
    return buf

class DualSenseHIDOutput:
    def __init__(self, force_mock: bool = False):
        self.device = None
        self.mock = force_mock

        if not self.mock and hid is not None:
            for pid in DUALSENSE_PIDS:
                matches = hid.enumerate(SONY_VID, pid)
                if matches:
                    try:
                        dev = hid.device()
                        dev.open(SONY_VID, pid)
                        dev.set_nonblocking(True)
                        self.device = dev
                        print(f"[HID] Connected to DualSense (PID=0x{pid:04X})")
                        break
                    except OSError as e:
                        print(f"[HID] Found DualSense but could not open ({e}); falling back to mock.")

        if self.device is None:
            self.mock = True
            print("[HID] Running in MOCK mode (printing 48-byte USB HID hex packets)")

    def send(self, left: TriggerState, right: TriggerState) -> None:
        pkt = build_trigger_packet(left, right)
        if self.device is not None:
            try:
                self.device.write(pkt)
            except OSError as e:
                print(f"[HID] Write failed ({e}) — switching to mock mode")
                self.device = None
                self.mock = True

        if self.mock:
            hex_str = " ".join(f"{b:02X}" for b in pkt)
            print(f"[HID 48B] {hex_str}")
            print(
                f"   R={right.mode.name}({right.start},{right.end},{right.force}) | "
                f"L={left.mode.name}({left.start},{left.end},{left.force})"
            )

    def close(self) -> None:
        if self.device is not None:
            try:
                self.send(TriggerState(), TriggerState())
                self.device.close()
            except OSError:
                pass

SAMPLE_RATE = 48000
BLOCK_SIZE = 512

class HapticsAudioEngine:
    def __init__(self, cues_dir: Path, force_mock: bool = False, forced_device: int | None = None):
        self.cues_dir = cues_dir
        self.mock = force_mock
        self.lock = threading.Lock()
        self.active_cues: list[str] = []
        self.mixing_type: MixingType = MixingType.ADD
        self.playheads: dict[str, int] = {}
        self.cue_bank: dict[str, np.ndarray] = {}
        self.stream = None

        self._load_wav_cues()

        if sd is None:
            print("[AUDIO] sounddevice not installed — audio haptics disabled")
            return

        dev_idx, channels, is_dualsense = self._find_output_device(forced_device)
        if dev_idx is None:
            print("[AUDIO] No audio output device found — audio haptics disabled")
            return

        self.is_dualsense = is_dualsense
        self.out_channels = channels

        try:
            self.stream = sd.OutputStream(
                device=dev_idx,
                samplerate=SAMPLE_RATE,
                blocksize=BLOCK_SIZE,
                channels=self.out_channels,
                dtype="float32",
                callback=self._audio_callback,
            )
            self.stream.start()
            dev_name = sd.query_devices()[dev_idx]["name"]
            mode_label = "DualSense Voice Coils (Ch 3-4)" if is_dualsense else f"MOCK Speakers ({dev_name})"
            print(f"[AUDIO] Started {mode_label} on device #{dev_idx}")
        except Exception as e:
            print(f"[AUDIO] Failed to open audio stream ({e})")
            self.stream = None

    def _find_output_device(self, forced_device: int | None = None) -> tuple[int | None, int, bool]:
        devices = sd.query_devices()

        if forced_device is not None:
            max_ch = min(2, devices[forced_device].get("max_output_channels", 2))
            return forced_device, max_ch, False

        if not self.mock:
            for idx, dev in enumerate(devices):
                name = dev.get("name", "")
                if "Wireless Controller" in name and dev.get("max_output_channels", 0) >= 4:
                    return idx, 4, True

        for preferred in ("pipewire", "pulse", "default"):
            for idx, dev in enumerate(devices):
                if preferred in dev.get("name", "").lower() and dev.get("max_output_channels", 0) >= 2:
                    return idx, 2, False

        default_out = sd.default.device[1]
        if default_out is not None and default_out >= 0:
            max_ch = min(2, devices[default_out].get("max_output_channels", 2))
            if max_ch >= 1:
                return default_out, max_ch, False
        return None, 0, False

    def _load_wav_cues(self) -> None:
        if not self.cues_dir.exists():
            self.cues_dir.mkdir(parents=True, exist_ok=True)
            return

        for wav_path in self.cues_dir.glob("*.wav"):
            try:
                with wave.open(str(wav_path), "rb") as wf:
                    n_ch = wf.getnchannels()
                    sampwidth = wf.getsampwidth()
                    raw = wf.readframes(wf.getnframes())

                if sampwidth == 2:
                    data = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                elif sampwidth == 1:
                    data = (np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 128.0) / 128.0
                else:
                    continue

                if n_ch == 1:
                    stereo = np.column_stack((data, data))
                else:
                    stereo = data.reshape(-1, n_ch)[:, :2]

                self.cue_bank[wav_path.stem] = stereo
                print(f"[AUDIO] Loaded cue '{wav_path.stem}' ({len(stereo)} frames)")
            except Exception as e:
                print(f"[AUDIO] Could not load {wav_path.name}: {e}")

    def _get_or_synth_cue(self, name: str) -> np.ndarray:
        if name not in self.cue_bank:
            t = np.arange(SAMPLE_RATE, dtype=np.float32) / SAMPLE_RATE
            # Clear audible range (260-560 Hz) with 2nd harmonic + gentle 4 Hz pulse so you can easily hear each cue
            base_freq = 260.0 + (abs(hash(name)) % 300)
            envelope = 0.65 + 0.35 * np.sin(2.0 * np.pi * 4.0 * t)
            wave_mono = envelope * (
                0.65 * np.sin(2.0 * np.pi * base_freq * t)
                + 0.25 * np.sin(4.0 * np.pi * base_freq * t)
            )
            self.cue_bank[name] = np.column_stack((wave_mono, wave_mono))
        return self.cue_bank[name]

    def update(self, cues: list[str], mix: MixingType) -> None:
        with self.lock:
            self.active_cues = list(cues)
            self.mixing_type = mix
            for dead in [k for k in self.playheads if k not in self.active_cues]:
                del self.playheads[dead]

    def _audio_callback(self, outdata: np.ndarray, frames: int, time_info, status) -> None:
        outdata.fill(0.0)
        with self.lock:
            cues = list(self.active_cues)
            mix = self.mixing_type

        if not cues:
            return

        layers: list[np.ndarray] = []
        for name in cues:
            buf = self._get_or_synth_cue(name)
            pos = self.playheads.get(name, 0)
            n = len(buf)
            chunk = np.empty((frames, 2), dtype=np.float32)

            idx = 0
            while idx < frames:
                take = min(frames - idx, n - pos)
                chunk[idx:idx + take] = buf[pos:pos + take]
                pos = (pos + take) % n
                idx += take

            self.playheads[name] = pos
            layers.append(chunk)

        if len(layers) == 1 or mix == MixingType.ADD:
            mixed = np.sum(layers, axis=0)
        elif mix == MixingType.NORMALIZE:
            mixed = np.sum(layers, axis=0) / len(layers)
        elif mix == MixingType.PEAK:
            stacked = np.stack(layers, axis=0)
            idx_max = np.argmax(np.abs(stacked), axis=0)
            mixed = np.take_along_axis(stacked, idx_max[None, :, :], axis=0)[0]


        elif mix == MixingType.DUCK:
            bg = np.sum(layers[:-1], axis=0) * 0.25
            mixed = bg + layers[-1]
        elif mix == MixingType.MODULATE:
            carrier = layers[0]
            mod = np.mean([np.abs(layer) for layer in layers[1:]], axis=0)
            mixed = carrier * np.clip(mod * 2.5, 0.1, 1.5)
        else:
            mixed = np.sum(layers, axis=0)

        mixed = np.clip(mixed, -1.0, 1.0)

        if self.is_dualsense and self.out_channels >= 4:
            outdata[:, 2] = mixed[:, 0]
            outdata[:, 3] = mixed[:, 1]
        else:
            outdata[:, :self.out_channels] = mixed[:, :self.out_channels] * 0.7

    def close(self) -> None:
        if self.stream is not None:
            self.stream.stop()
            self.stream.close()


class DualSenseNTClient:
    def __init__(
        self,
        hid_out: DualSenseHIDOutput,
        audio_out: HapticsAudioEngine,
        nt_prefix: str = "DualSense",
        team: int | None = None,
        server: str | None = None,
    ):
        self.hid_out = hid_out
        self.audio_out = audio_out
        clean_prefix = nt_prefix.strip("/")
        self.base = f"/SmartDashboard/{clean_prefix}"

        self.last_left = TriggerState()
        self.last_right = TriggerState()
        self.last_haptics: list[str] = []
        self.last_mix = MixingType.ADD

        self.inst = ntcore.NetworkTableInstance.getDefault()
        self.poller = ntcore.NetworkTableListenerPoller(self.inst)
        self.poller.addLogger(40, 50)

        opts = ntcore.PubSubOptions(periodic=0.01, sendAll=True)

        self.subs = {
            "L_mode": self.inst.getStringTopic(f"{self.base}/Triggers/Left/Mode").subscribe("0", opts),
            "L_force": self.inst.getDoubleTopic(f"{self.base}/Triggers/Left/Force").subscribe(0.0, opts),
            "L_start": self.inst.getDoubleTopic(f"{self.base}/Triggers/Left/Start").subscribe(0.0, opts),
            "L_end": self.inst.getDoubleTopic(f"{self.base}/Triggers/Left/End").subscribe(0.0, opts),
            "R_mode": self.inst.getStringTopic(f"{self.base}/Triggers/Right/Mode").subscribe("0", opts),
            "R_force": self.inst.getDoubleTopic(f"{self.base}/Triggers/Right/Force").subscribe(0.0, opts),
            "R_start": self.inst.getDoubleTopic(f"{self.base}/Triggers/Right/Start").subscribe(0.0, opts),
            "R_end": self.inst.getDoubleTopic(f"{self.base}/Triggers/Right/End").subscribe(0.0, opts),
            "H_type": self.inst.getStringArrayTopic(f"{self.base}/Haptics/Type").subscribe([], opts),
            "H_mix": self.inst.getDoubleTopic(f"{self.base}/Haptics/Mix").subscribe(0.0, opts),
        }

        self.multi_sub = ntcore.MultiSubscriber(self.inst, [f"{self.base}/"], opts)
        self.poller.addConnectionListener(True)
        self.poller.addListener(
            self.multi_sub,
            ntcore.EventFlags.kValueAll | ntcore.EventFlags.kImmediate,
        )

        self.inst.startClient4("DualSenseBridge")

        if server:
            self.inst.setServer(server)
        elif team is not None:
            self.inst.setServerTeam(team)
        else:
            self.inst.setServer("127.0.0.1")

        print(f"[NT4] Waiting for robot server ({server or team or '127.0.0.1'})...")

    def poll(self) -> None:
        events = self.poller.readQueue()
        if not events:
            return

        updated = False
        for event in events:
            if event.is_(ntcore.EventFlags.kConnected):
                print("[NT4] CONNECTED")
            elif event.is_(ntcore.EventFlags.kDisconnected):
                print("[NT4] DISCONNECTED -> Failsafe Reset")
                self._apply_state(
                    TriggerState(),
                    TriggerState(),
                    [],
                    MixingType.ADD,
                    force=True,
                )
            elif event.is_(ntcore.EventFlags.kValueAll):
                updated = True

        if updated:
            left = TriggerState(
                mode=TriggerMode.parse(self.subs["L_mode"].get()),
                start=int(self.subs["L_start"].get()),
                end=int(self.subs["L_end"].get()),
                force=int(self.subs["L_force"].get()),
            )
            right = TriggerState(
                mode=TriggerMode.parse(self.subs["R_mode"].get()),
                start=int(self.subs["R_start"].get()),
                end=int(self.subs["R_end"].get()),
                force=int(self.subs["R_force"].get()),
            )
            haptics = list(self.subs["H_type"].get())
            mix = MixingType.parse(int(self.subs["H_mix"].get()))

            self._apply_state(left, right, haptics, mix)

    def _apply_state(
        self,
        left: TriggerState,
        right: TriggerState,
        haptics: list[str],
        mix: MixingType,
        force: bool = False,
    ) -> None:
        if force or left != self.last_left or right != self.last_right:
            self.last_left = left
            self.last_right = right
            self.hid_out.send(left, right)

        if force or haptics != self.last_haptics or mix != self.last_mix:
            self.last_haptics = haptics
            self.last_mix = mix
            self.audio_out.update(haptics, mix)
            print(f"[HAPTICS] cues={haptics} | mix={mix.name}")

    def stop(self) -> None:
        self.poller.close()
        self.multi_sub.close()
        for sub in self.subs.values():
            sub.close()
        self.inst.stopClient()


def main() -> None:
    parser = argparse.ArgumentParser(description="FRC DualSense NT4 Bridge")
    parser.add_argument("--team", type=int, help="FRC team number (e.g., 254)")
    parser.add_argument("--server", type=str, help="Explicit server IP (e.g., 127.0.0.1)")
    parser.add_argument("--prefix", type=str, default="DualSense", help="SmartDashboard prefix")
    parser.add_argument("--cues", type=str, default="cues", help="Directory containing .wav haptic files")
    parser.add_argument("--device", type=int, help="Force specific audio device index")
    parser.add_argument("--mock", action="store_true", help="Force mock mode (hex output + speakers)")
    args = parser.parse_args()

    hid_out = DualSenseHIDOutput(force_mock=args.mock)
    audio_out = HapticsAudioEngine(
        cues_dir=Path(args.cues),
        force_mock=args.mock,
        forced_device=args.device,
    )
    client = DualSenseNTClient(
        hid_out=hid_out,
        audio_out=audio_out,
        nt_prefix=args.prefix,
        team=args.team,
        server=args.server,
    )

    running = True

    def handle_sigint(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sigint)
    signal.signal(signal.SIGTERM, handle_sigint)

    try:
        while running:
            client.poll()
            time.sleep(0.01)
    finally:
        print("\\nShutting down DualSense Bridge...")
        client.stop()
        audio_out.close()
        hid_out.close()


if __name__ == "__main__":
    main()
