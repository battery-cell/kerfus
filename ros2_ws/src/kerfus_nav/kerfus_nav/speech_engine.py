#!/usr/bin/env python3
"""Multi-backend speech recognition, microphone VAD capture, and TTS for Kerfus.

Audio capture uses standard Linux CLI tools (`parec` / `arecord`) or `sounddevice`
so users do NOT have to fight PyAudio/PortAudio C-header compilation issues on
Ubuntu or Raspberry Pi 4.

Supported Speech-to-Text (STT) backends (auto-detected in order):
  1. `vosk`           — Fast, lightweight offline STT (great for Raspberry Pi 4 & desktop)
  2. `faster_whisper` — High-accuracy offline CTranslate2 Whisper
  3. `whisper`        — OpenAI Whisper offline
  4. `google`         — `SpeechRecognition` Google Web Speech API (online)
  5. `sphinx`         — `SpeechRecognition` PocketSphinx (offline)
  6. `none`           — Disabled (falls back to text / `/kerfus/voice_command` ROS topic)

How this script works:
1. Audio Capture & Utilities: Streams 16 kHz 16-bit mono PCM audio from `parec`,
   `arecord`, or `sounddevice`, computes normalized RMS loudness, and packs raw
   PCM into in-memory WAV containers when needed by an STT backend.
2. Voice Activity Detection (`EnergyVAD`): Segments a continuous PCM stream into
   complete spoken utterances using an adaptive background-noise floor, a short
   pre-roll buffer, and a silence timeout.
3. Multi-Backend STT (`SpeechRecognizer` + `ContinuousMicListener`): Auto-detects
   the best installed STT engine, converts captured utterances into transcripts
   (either push-to-talk or on a background listener thread), and passes transcripts
   to caller callbacks.
4. Spoken Feedback (`TextToSpeech`): Announces robot replies asynchronously using
   `spd-say`, `espeak-ng`, `espeak`, or `pyttsx3` without blocking the caller.
"""

from collections import deque
import io
import json
import os
import shutil
import subprocess
import tempfile
import threading
import time
import wave
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np


# --- Audio Format Constants & Low-Level PCM Helpers ---

SAMPLE_RATE = 16000  # 16 kHz standard rate expected by Vosk and Whisper
SAMPLE_WIDTH = 2     # 16-bit signed little-endian PCM (2 bytes per sample)
CHANNELS = 1         # Mono microphone capture


def pcm16_to_wav_bytes(pcm_bytes: bytes, sample_rate: int = SAMPLE_RATE) -> bytes:
    """Wrap raw 16-bit mono little-endian PCM bytes in an in-memory RIFF/WAV container."""
    # `wave.open` writes the 44-byte RIFF/fmt/data WAV header followed by the PCM payload.
    buf = io.BytesIO()
    with wave.open(buf, 'wb') as wf:
        wf.setnchannels(CHANNELS)
        wf.setsampwidth(SAMPLE_WIDTH)
        wf.setframerate(sample_rate)
        wf.writeframes(pcm_bytes)
    return buf.getvalue()


def pcm_rms(pcm_bytes: bytes) -> float:
    """Compute normalized RMS energy (0.0 .. 1.0) of 16-bit signed PCM audio."""
    if not pcm_bytes:
        return 0.0
    # Convert signed int16 samples (-32768..32767) to float32 before squaring to prevent int16 overflow.
    arr = np.frombuffer(pcm_bytes, dtype=np.int16).astype(np.float32)
    if arr.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(arr * arr)) / 32768.0)


# --- Backend & Audio-Tool Discovery ---

def find_vosk_model(explicit_path: str = '') -> Optional[str]:
    """Locate a downloaded Vosk model directory by checking explicit, env, and default paths."""
    candidates: List[str] = []
    if explicit_path:
        candidates.append(os.path.abspath(os.path.expanduser(explicit_path)))
    env_path = os.environ.get('KERFUS_VOSK_MODEL', '').strip()
    if env_path:
        candidates.append(os.path.abspath(os.path.expanduser(env_path)))

    search_roots = [
        os.path.expanduser('~/.cache/kerfus'),
        os.path.expanduser('~/.local/share/kerfus'),
        os.path.expanduser('~/vosk_models'),
        os.path.expanduser('~'),
        '/usr/share/vosk',
    ]
    for root in search_roots:
        if not os.path.isdir(root):
            continue
        try:
            for entry in sorted(os.listdir(root)):
                if 'vosk-model' in entry.lower():
                    candidates.append(os.path.join(root, entry))
        except OSError:
            pass

    # Valid unpacked Vosk models contain acoustic/config subfolders (`am/`, `conf/`) or `final.mdl`.
    for path in candidates:
        if os.path.isdir(path) and (
            os.path.isdir(os.path.join(path, 'am'))
            or os.path.isdir(os.path.join(path, 'conf'))
            or os.path.isfile(os.path.join(path, 'final.mdl'))
        ):
            return path
    return None


def detect_available_backends(vosk_model_path: str = '') -> Dict[str, Tuple[bool, str]]:
    """Probe installed Python STT backends and report `(available, detail)` for each."""
    results: Dict[str, Tuple[bool, str]] = {}

    # 1. Vosk (requires both the Python package and an unpacked model directory)
    try:
        import vosk  # noqa: F401
        model_dir = find_vosk_model(vosk_model_path)
        if model_dir:
            results['vosk'] = (True, f'ready (model: {model_dir})')
        else:
            results['vosk'] = (
                False,
                'vosk installed, but no model found (download vosk-model-small-en-us-0.15 into ~/.cache/kerfus/)',
            )
    except ImportError:
        results['vosk'] = (False, 'not installed (`pip install vosk`)')

    # 2. faster-whisper
    try:
        import faster_whisper  # noqa: F401
        results['faster_whisper'] = (True, 'ready (offline CTranslate2 Whisper)')
    except ImportError:
        results['faster_whisper'] = (False, 'not installed (`pip install faster-whisper`)')

    # 3. openai-whisper
    try:
        import whisper  # noqa: F401
        results['whisper'] = (True, 'ready (offline OpenAI Whisper)')
    except ImportError:
        results['whisper'] = (False, 'not installed (`pip install openai-whisper`)')

    # 4. SpeechRecognition (Google online + PocketSphinx offline)
    try:
        import speech_recognition  # noqa: F401
        results['google'] = (True, 'ready (SpeechRecognition + Google Web Speech API)')
        try:
            import pocketsphinx  # noqa: F401
            results['sphinx'] = (True, 'ready (SpeechRecognition + offline PocketSphinx)')
        except ImportError:
            results['sphinx'] = (False, 'pocketsphinx not installed (`pip install pocketsphinx`)')
    except ImportError:
        results['google'] = (False, 'not installed (`pip install SpeechRecognition`)')
        results['sphinx'] = (False, 'not installed (`pip install SpeechRecognition pocketsphinx`)')

    return results


def install_instructions() -> str:
    """Return a human-friendly setup message when no STT backend is installed."""
    return (
        'No microphone STT backend is currently installed. Install ANY ONE of these:\n'
        '  1) Offline (recommended for RPi4 & desktop):  pip install vosk\n'
        '     and unpack vosk-model-small-en-us-0.15 into ~/.cache/kerfus/\n'
        '  2) Offline (high accuracy):                   pip install faster-whisper\n'
        '  3) Online (quickest setup):                   pip install SpeechRecognition\n'
        'Meanwhile, text commands and `/kerfus/voice_command` ROS 2 topic work immediately!'
    )


def detect_audio_capture_tool() -> Optional[str]:
    """Choose the best available Linux microphone capture mechanism."""
    # Prefer PulseAudio/PipeWire `parec` on desktop (respects default mic),
    # then ALSA `arecord` (works headless on Raspberry Pi 4), then `sounddevice`.
    if shutil.which('parec'):
        # Verify the PulseAudio/PipeWire daemon is reachable before choosing `parec`
        # (headless SSH / container environments often have the binary installed without a running server).
        if shutil.which('pactl'):
            try:
                proc = subprocess.run(
                    ['pactl', 'info'],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=1.5,
                    check=False,
                )
                if proc.returncode == 0:
                    return 'parec'
            except Exception:
                pass
    if shutil.which('arecord'):
        return 'arecord'
    try:
        import sounddevice  # noqa: F401
        return 'sounddevice'
    except ImportError:
        pass
    # Last resort: use `parec` even if `pactl` wasn't installed to probe it.
    if shutil.which('parec'):
        return 'parec'
    return None


# --- Voice Activity Detection (Energy-Based VAD) ---

class EnergyVAD:
    """Pure-Python/NumPy adaptive energy Voice Activity Detector.

    Implements a two-state machine (`idle` <-> `in_speech`) over fixed-size
    16-bit mono PCM chunks and yields a complete speech utterance whenever
    speech starts and is followed by `silence_sec` of quiet (or hits `max_utterance_sec`).
    """

    def __init__(
        self,
        sample_rate: int = SAMPLE_RATE,
        chunk_ms: int = 50,
        energy_threshold: float = 0.015,
        adaptive_noise_floor: bool = True,
        silence_sec: float = 0.85,
        min_speech_sec: float = 0.30,
        max_utterance_sec: float = 10.0,
        pre_roll_sec: float = 0.30,
    ):
        """Initialize timing thresholds, pre-roll ring buffer, and ambient noise floor."""
        self.sample_rate = sample_rate
        self.chunk_ms = chunk_ms
        self.base_threshold = float(energy_threshold)
        self.adaptive = bool(adaptive_noise_floor)
        self.silence_chunks = max(1, int(round(silence_sec * 1000.0 / chunk_ms)))
        self.min_speech_chunks = max(1, int(round(min_speech_sec * 1000.0 / chunk_ms)))
        self.max_chunks = max(2, int(round(max_utterance_sec * 1000.0 / chunk_ms)))
        # Keep a short rolling history while idle so the first consonant of a word isn't clipped.
        self.pre_roll: deque = deque(maxlen=max(1, int(round(pre_roll_sec * 1000.0 / chunk_ms))))

        self.noise_floor = self.base_threshold * 0.4
        self._in_speech = False
        self._speech_chunks = 0
        self._quiet_chunks = 0
        self._buffer: List[bytes] = []

    @property
    def active_threshold(self) -> float:
        """Current RMS speech-trigger threshold (floor-clamped at `base_threshold`)."""
        if not self.adaptive:
            return self.base_threshold
        # Require speech to stand out clearly (2.8x) above the estimated room noise floor.
        return max(self.base_threshold, self.noise_floor * 2.8)

    def reset(self):
        """Clear any in-progress utterance and return to the idle listening state."""
        self._in_speech = False
        self._speech_chunks = 0
        self._quiet_chunks = 0
        self._buffer.clear()
        self.pre_roll.clear()

    def process_chunk(self, pcm_chunk: bytes) -> Optional[bytes]:
        """Feed one PCM chunk; return complete utterance PCM bytes when speech finishes."""
        rms = pcm_rms(pcm_chunk)
        thresh = self.active_threshold

        # State 1: IDLE — buffer pre-roll audio and wait for RMS energy to cross the trigger threshold.
        if not self._in_speech:
            self.pre_roll.append(pcm_chunk)
            if rms >= thresh:
                self._in_speech = True
                self._speech_chunks = 1
                self._quiet_chunks = 0
                self._buffer = list(self.pre_roll)
            else:
                # Slowly track ambient room noise via an exponential moving average while quiet.
                if self.adaptive:
                    self.noise_floor = 0.96 * self.noise_floor + 0.04 * rms
            return None

        # State 2: IN_SPEECH — keep recording with 0.75x hysteresis so brief dips between words
        # don't prematurely end the utterance.
        self._buffer.append(pcm_chunk)
        if rms >= thresh * 0.75:
            self._speech_chunks += 1
            self._quiet_chunks = 0
        else:
            self._quiet_chunks += 1

        reached_silence = self._quiet_chunks >= self.silence_chunks
        reached_max = len(self._buffer) >= self.max_chunks

        if reached_silence or reached_max:
            # Discard very short spikes (clicks, coughs, bumps) below `min_speech_chunks`.
            utterance = b''.join(self._buffer) if self._speech_chunks >= self.min_speech_chunks else None
            self._in_speech = False
            self._speech_chunks = 0
            self._quiet_chunks = 0
            self._buffer = []
            self.pre_roll.clear()
            return utterance

        return None


# --- Speech-to-Text Engine (Multi-Backend Fallback) ---

class SpeechRecognizer:
    """Unified Speech-to-Text recognizer supporting multiple offline and online backends."""

    def __init__(
        self,
        backend: str = 'auto',
        vosk_model_path: str = '',
        whisper_model: str = 'tiny.en',
        language: str = 'en',
        audio_device: str = '',
        energy_threshold: float = 0.015,
        logger: Optional[Callable[[str], None]] = None,
    ):
        """Configure and initialize the requested (or auto-detected) STT backend."""
        self.requested_backend = (backend or 'auto').strip().lower()
        self.vosk_model_path = vosk_model_path
        self.whisper_model_name = whisper_model or 'tiny.en'
        self.language = language or 'en'
        self.audio_device = audio_device
        self.energy_threshold = float(energy_threshold)
        self._log = logger or (lambda msg: None)

        self.active_backend: str = 'none'
        self._vosk_model = None
        self._whisper_model = None
        self._sr_recognizer = None
        self._grammar_phrases: List[str] = []

        self._init_backend()

    def _init_backend(self):
        """Try candidate STT backends in priority order until one initializes cleanly."""
        if self.requested_backend in ('none', 'off', 'disabled', 'text'):
            self.active_backend = 'none'
            return

        available = detect_available_backends(self.vosk_model_path)
        # In `auto` mode, prefer fast offline engines first before falling back to online APIs.
        order = (
            ['vosk', 'faster_whisper', 'whisper', 'google', 'sphinx']
            if self.requested_backend == 'auto'
            else [self.requested_backend]
        )

        for name in order:
            ok, detail = available.get(name, (False, 'unknown backend'))
            if not ok:
                if self.requested_backend != 'auto':
                    self._log(f'Requested STT backend "{name}" unavailable: {detail}')
                continue
            try:
                if name == 'vosk':
                    import vosk
                    vosk.SetLogLevel(-1)  # Silence verbose Kaldi startup logs
                    model_dir = find_vosk_model(self.vosk_model_path)
                    self._vosk_model = vosk.Model(model_dir)
                elif name == 'faster_whisper':
                    from faster_whisper import WhisperModel
                    self._whisper_model = WhisperModel(
                        self.whisper_model_name, device='cpu', compute_type='int8'
                    )
                elif name == 'whisper':
                    import whisper
                    self._whisper_model = whisper.load_model(self.whisper_model_name)
                elif name in ('google', 'sphinx'):
                    import speech_recognition as sr
                    self._sr_recognizer = sr.Recognizer()
                self.active_backend = name
                self._log(f'Speech recognizer initialized with backend: {name} ({detail})')
                return
            except Exception as exc:
                self._log(f'Failed to initialize STT backend "{name}": {exc}')

        self.active_backend = 'none'

    @property
    def is_ready(self) -> bool:
        """Return True if an STT backend was successfully loaded."""
        return self.active_backend != 'none'

    def set_vocabulary_hints(self, phrases: List[str]):
        """Provide zone names/aliases to bias recognition on backends that support prompts."""
        cleaned = [p.strip().lower() for p in phrases if p and p.strip()]
        self._grammar_phrases = sorted(set(cleaned))

    def transcribe_pcm16(self, pcm_bytes: bytes, sample_rate: int = SAMPLE_RATE) -> str:
        """Transcribe a single 16-bit mono PCM utterance into plain text."""
        if not pcm_bytes or not self.is_ready:
            return ''

        # Vosk consumes raw 16-bit PCM bytes directly.
        if self.active_backend == 'vosk':
            import vosk
            rec = vosk.KaldiRecognizer(self._vosk_model, sample_rate)
            rec.AcceptWaveform(pcm_bytes)
            res = json.loads(rec.FinalResult() or '{}')
            return str(res.get('text', '')).strip()

        # Whisper engines expect normalized float32 waveforms in [-1.0, 1.0].
        if self.active_backend == 'faster_whisper':
            audio_f32 = np.frombuffer(pcm_bytes, dtype=np.int16).astype(np.float32) / 32768.0
            prompt = (
                'Robot navigation areas: ' + ', '.join(self._grammar_phrases[:30])
                if self._grammar_phrases
                else None
            )
            segments, _ = self._whisper_model.transcribe(
                audio_f32,
                language=self.language,
                initial_prompt=prompt,
                vad_filter=False,
            )
            return ' '.join(seg.text.strip() for seg in segments).strip()

        if self.active_backend == 'whisper':
            audio_f32 = np.frombuffer(pcm_bytes, dtype=np.int16).astype(np.float32) / 32768.0
            res = self._whisper_model.transcribe(
                audio_f32,
                language=self.language,
                fp16=False,
            )
            return str(res.get('text', '')).strip()

        # SpeechRecognition expects a WAV file stream, so wrap the PCM bytes in memory.
        if self.active_backend in ('google', 'sphinx'):
            import speech_recognition as sr
            wav_bytes = pcm16_to_wav_bytes(pcm_bytes, sample_rate=sample_rate)
            with sr.AudioFile(io.BytesIO(wav_bytes)) as src:
                audio = self._sr_recognizer.record(src)
            try:
                if self.active_backend == 'google':
                    return str(
                        self._sr_recognizer.recognize_google(audio, language=self.language)
                    ).strip()
                return str(self._sr_recognizer.recognize_sphinx(audio)).strip()
            except sr.UnknownValueError:
                return ''
            except sr.RequestError as exc:
                self._log(f'Speech recognition request failed: {exc}')
                return ''

        return ''

    def record_push_to_talk(self, max_seconds: float = 5.0) -> bytes:
        """Record a single utterance (stopping early on silence) using system audio."""
        tool = detect_audio_capture_tool()
        if tool is None:
            raise RuntimeError('No audio capture tool found (need parec, arecord, or sounddevice).')

        chunk_ms = 50
        chunk_bytes = int(SAMPLE_RATE * (chunk_ms / 1000.0)) * SAMPLE_WIDTH
        vad = EnergyVAD(
            sample_rate=SAMPLE_RATE,
            chunk_ms=chunk_ms,
            energy_threshold=self.energy_threshold,
            silence_sec=0.85,
            min_speech_sec=0.25,
            max_utterance_sec=max_seconds,
        )

        collected: List[bytes] = []
        deadline = time.monotonic() + max_seconds
        proc = self._spawn_capture_process(tool)
        try:
            if proc is not None:
                while time.monotonic() < deadline:
                    chunk = proc.stdout.read(chunk_bytes)
                    if not chunk:
                        break
                    collected.append(chunk)
                    utt = vad.process_chunk(chunk)
                    if utt is not None:
                        return utt
            else:
                # Fallback when using `sounddevice`: record a fixed window synchronously.
                import sounddevice as sd
                frames = int(SAMPLE_RATE * max_seconds)
                rec = sd.rec(frames, samplerate=SAMPLE_RATE, channels=1, dtype='int16')
                sd.wait()
                return rec.tobytes()
        finally:
            if proc is not None:
                proc.terminate()
                try:
                    proc.wait(timeout=1.0)
                except Exception:
                    proc.kill()
        return b''.join(collected)

    def _spawn_capture_process(self, tool: str) -> Optional[subprocess.Popen]:
        """Spawn a `parec` or `arecord` subprocess streaming raw 16 kHz mono s16le PCM to stdout."""
        if tool == 'parec':
            cmd = [
                'parec',
                '--format=s16le',
                f'--rate={SAMPLE_RATE}',
                f'--channels={CHANNELS}',
                '--latency-msec=50',
            ]
            if self.audio_device:
                cmd.extend(['--device', self.audio_device])
            return subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
            )
        if tool == 'arecord':
            cmd = [
                'arecord',
                '-q',
                '-t', 'raw',
                '-f', 'S16_LE',
                '-r', str(SAMPLE_RATE),
                '-c', str(CHANNELS),
            ]
            if self.audio_device:
                cmd.extend(['-D', self.audio_device])
            return subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
            )
        return None


# --- Continuous Background Microphone Listener ---

class ContinuousMicListener:
    """Background daemon thread that pairs `EnergyVAD` with `SpeechRecognizer`."""

    def __init__(
        self,
        recognizer: SpeechRecognizer,
        on_transcript: Callable[[str], None],
        on_error: Optional[Callable[[str], None]] = None,
        silence_sec: float = 0.85,
        energy_threshold: float = 0.015,
    ):
        """Initialize callbacks and VAD parameters for continuous listening."""
        self.recognizer = recognizer
        self.on_transcript = on_transcript
        self.on_error = on_error or (lambda _msg: None)
        self.silence_sec = silence_sec
        self.energy_threshold = energy_threshold

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._proc: Optional[subprocess.Popen] = None

    def start(self) -> bool:
        """Start the background capture thread; return False if STT or mic capture is unavailable."""
        if not self.recognizer.is_ready:
            return False
        tool = detect_audio_capture_tool()
        if tool is None:
            self.on_error('No microphone capture tool (parec/arecord/sounddevice) available.')
            return False
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run_loop, args=(tool,), name='kerfus_mic_listener', daemon=True
        )
        self._thread.start()
        return True

    def stop(self):
        """Signal the listener thread to exit and terminate any running capture subprocess."""
        self._stop_event.set()
        if self._proc is not None:
            try:
                self._proc.terminate()
            except Exception:
                pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _run_loop(self, tool: str):
        """Read 50 ms PCM chunks from the capture tool, segment via VAD, and transcribe utterances."""
        chunk_ms = 50
        chunk_bytes = int(SAMPLE_RATE * (chunk_ms / 1000.0)) * SAMPLE_WIDTH
        vad = EnergyVAD(
            sample_rate=SAMPLE_RATE,
            chunk_ms=chunk_ms,
            energy_threshold=self.energy_threshold,
            silence_sec=self.silence_sec,
        )

        if tool == 'sounddevice':
            self._run_sounddevice(vad, chunk_ms)
            return

        self._proc = self.recognizer._spawn_capture_process(tool)
        if self._proc is None or self._proc.stdout is None:
            self.on_error(f'Failed to start microphone capture with {tool}.')
            return

        try:
            while not self._stop_event.is_set():
                chunk = self._proc.stdout.read(chunk_bytes)
                if not chunk:
                    if not self._stop_event.is_set():
                        self.on_error(f'Microphone stream ({tool}) ended unexpectedly.')
                    break
                utterance = vad.process_chunk(chunk)
                if utterance:
                    self._handle_utterance(utterance)
        finally:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.0)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None

    def _run_sounddevice(self, vad: EnergyVAD, chunk_ms: int):
        """Stream microphone blocks using `sounddevice.RawInputStream` instead of a CLI subprocess."""
        import sounddevice as sd
        blocksize = int(SAMPLE_RATE * (chunk_ms / 1000.0))
        with sd.RawInputStream(
            samplerate=SAMPLE_RATE,
            blocksize=blocksize,
            channels=CHANNELS,
            dtype='int16',
        ) as stream:
            while not self._stop_event.is_set():
                data, _ = stream.read(blocksize)
                utterance = vad.process_chunk(bytes(data))
                if utterance:
                    self._handle_utterance(utterance)

    def _handle_utterance(self, pcm_bytes: bytes):
        """Transcribe a completed VAD utterance and forward non-empty text to `on_transcript`."""
        try:
            text = self.recognizer.transcribe_pcm16(pcm_bytes)
            if text:
                self.on_transcript(text)
        except Exception as exc:
            self.on_error(f'Transcription error: {exc}')


# --- Text-to-Speech Feedback ---

class TextToSpeech:
    """Lightweight non-blocking speech feedback using Linux TTS tools."""

    def __init__(self, enabled: bool = True):
        """Detect an available TTS backend and initialize serialization state."""
        self.enabled = bool(enabled)
        self._tool = self._detect_tool()
        # Lock ensures rapid back-to-back replies are spoken sequentially instead of overlapping.
        self._lock = threading.Lock()

    @staticmethod
    def _detect_tool() -> Optional[str]:
        """Return the first available TTS CLI binary or Python library, or None."""
        for cmd in ('spd-say', 'espeak-ng', 'espeak'):
            if shutil.which(cmd):
                return cmd
        try:
            import pyttsx3  # noqa: F401
            return 'pyttsx3'
        except ImportError:
            return None

    @property
    def available(self) -> bool:
        """Return True if a usable TTS engine was found on this machine."""
        return self._tool is not None

    def speak(self, text: str):
        """Speak `text` asynchronously on a daemon thread (no-op if disabled or unavailable)."""
        if not self.enabled or not self._tool or not text:
            return
        threading.Thread(target=self._speak_sync, args=(text,), daemon=True).start()

    def _speak_sync(self, text: str):
        """Invoke the chosen TTS backend while holding `_lock` to prevent overlapping audio."""
        with self._lock:
            try:
                if self._tool == 'spd-say':
                    subprocess.run(
                        ['spd-say', '--wait', text],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=10.0,
                        check=False,
                    )
                elif self._tool in ('espeak-ng', 'espeak'):
                    subprocess.run(
                        [self._tool, text],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=10.0,
                        check=False,
                    )
                elif self._tool == 'pyttsx3':
                    import pyttsx3
                    eng = pyttsx3.init()
                    eng.say(text)
                    eng.runAndWait()
            except Exception:
                pass


# --- Debugging Helpers ---

def save_pcm_to_tempfile(pcm_bytes: bytes) -> str:
    """Write raw PCM audio to a temporary WAV file and return its path (useful for debugging)."""
    fd, path = tempfile.mkstemp(prefix='kerfus_voice_', suffix='.wav')
    os.close(fd)
    with open(path, 'wb') as f:
        f.write(pcm16_to_wav_bytes(pcm_bytes))
    return path
