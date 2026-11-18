"""
Voice Annunciation Engine.
Asynchronous, non-blocking audio voice alerts and styled terminal banners
for multi-UAV swarm flight milestones with dedicated stdout 'SAY:' stream for client piping.
"""

from __future__ import annotations
import logging
import os
import queue
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from typing import Optional

logger = logging.getLogger(__name__)


class VoiceAnnouncer:
    """
    Non-blocking voice alert engine with background worker thread, local TTS,
    PulseAudio/ALSA playback routing, styled terminal banners, and instant 'SAY:' stdout stream.
    """

    def __init__(self, enabled: bool = False):
        self.enabled = enabled
        self._speech_queue: queue.Queue[str] = queue.Queue(maxsize=100)
        self._running = enabled
        self._worker_thread: Optional[threading.Thread] = None
        self._tts_bin: Optional[str] = None
        self._player_bin: Optional[str] = None
        self._env: dict = {}

        if self.enabled:
            self._start_engine()

    def _start_engine(self) -> None:
        """Start audio binaries detection and worker loop."""
        self._tts_bin = self._detect_tts_binary()
        self._player_bin = self._detect_player_binary()
        self._env = self._build_audio_env()
        self._running = True
        self._worker_thread = threading.Thread(target=self._worker_loop, daemon=True, name="VoiceAnnouncerWorker")
        self._worker_thread.start()
        logger.info(
            "[VoiceAnnouncer] Initialized (TTS: %s, Player: %s, Enabled: %s)",
            self._tts_bin or "None",
            self._player_bin or "None",
            self.enabled,
        )

    def enable(self) -> None:
        """Dynamically enable voice announcer if previously disabled."""
        if not self.enabled:
            self.enabled = True
            if not self._worker_thread or not self._worker_thread.is_alive():
                self._start_engine()

    def _detect_tts_binary(self) -> Optional[str]:
        """Detect available local TTS synthesis engine."""
        for binary in ("espeak-ng", "espeak", "spd-say"):
            p = shutil.which(binary)
            if p:
                return p
        return None

    def _detect_player_binary(self) -> Optional[str]:
        """Detect audio player binary for synthesized WAV playback."""
        for binary in ("paplay", "aplay", "play", "ffplay"):
            p = shutil.which(binary)
            if p:
                return p
        return None

    def _build_audio_env(self) -> dict:
        """Construct environment targeting active user PulseAudio / ALSA session."""
        env = os.environ.copy()
        uid = os.getuid()
        runtime_dir = f"/run/user/{uid}"
        pulse_socket = f"{runtime_dir}/pulse/native"
        
        env["XDG_RUNTIME_DIR"] = runtime_dir
        if os.path.exists(pulse_socket):
            env["PULSE_SERVER"] = f"unix:{pulse_socket}"
        return env

    def _worker_loop(self) -> None:
        """Background thread worker pulling speech tasks from queue."""
        while self._running:
            try:
                text = self._speech_queue.get(timeout=0.5)
            except queue.Empty:
                continue

            if not text:
                continue

            try:
                # Synthesize and play audio locally if possible
                wav_path = os.path.join(tempfile.gettempdir(), f"uavx_speech_{os.getpid()}_{int(time.time()*1000)%100000}.wav")
                if self._tts_bin and "espeak" in self._tts_bin:
                    subprocess.run(
                        [self._tts_bin, "-s", "165", "-w", wav_path, text],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        env=self._env,
                        timeout=3.0,
                    )
                    if os.path.exists(wav_path) and os.path.getsize(wav_path) > 44:
                        if self._player_bin:
                            subprocess.run(
                                [self._player_bin, wav_path],
                                stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL,
                                env=self._env,
                                timeout=4.0,
                            )
                        try:
                            os.remove(wav_path)
                        except OSError:
                            pass
                elif self._tts_bin and "spd-say" in self._tts_bin:
                    subprocess.run(
                        [self._tts_bin, "-r", "10", text],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        env=self._env,
                        timeout=3.0,
                    )
            except Exception as e:
                logger.debug("[VoiceAnnouncer] Audio playback exception: %s", e)

            self._speech_queue.task_done()

    def announce(self, text: str) -> None:
        """
        Post voice announcement: prints unbuffered 'SAY:' line for SSH client piping,
        styled banner for terminal viewing, broadcasts to mobile SSE clients,
        and enqueues audio.
        """
        if not self.enabled or not text:
            return

        # 1. Unbuffered SAY: line for Mac client pipe
        sys.stdout.write(f"SAY: {text}\n")
        sys.stdout.flush()

        # 2. Visual styled alert banner
        banner = f"\033[1;36m[VOICE ALERT]\033[0m \"{text}\""
        print(f"{banner}", flush=True)
        logger.info("[VOICE ALERT] \"%s\"", text)

        # 3. Broadcast to mobile SSE clients (Web Speech API)
        try:
            from uavx.telemetry.mobile_audio_server import broadcast_announcement
            broadcast_announcement(text)
        except Exception:
            pass

        # 4. Enqueue for local audio synthesis
        try:
            self._speech_queue.put_nowait(text)
        except queue.Full:
            pass

    def _format_uav_id(self, uav_id: str) -> str:
        """Normalize UAV_1 -> UAV 1 for clean TTS pronunciation."""
        return uav_id.replace("_", " ")

    def _format_poi_id(self, poi_id: str) -> str:
        """Normalize POI_1 -> Point of Interest 1 for clean robotic pronunciation."""
        m = re.match(r"(?:POI|poi)[-_]?(\d+)", poi_id)
        if m:
            return f"Point of Interest {m.group(1)}"
        return poi_id.replace("_", " ")

    # =========================================================================
    # Milestone Helpers (Concise Robotic Phrasing)
    # =========================================================================

    def announce_armed(self, uav_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} armed")

    def announce_ascending(self, uav_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} ascending")

    def announce_takeoff(self, uav_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} ascending")

    def announce_altitude_milestone(self, uav_id: str, alt_m: float) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} altitude is {int(round(alt_m))} meters")

    def announce_takeoff_successful(self) -> None:
        self.announce("Takeoff successful")

    def announce_poi_received(self, uav_id: str, poi_id: str, x: float, y: float, z: float) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} navigating to {self._format_poi_id(poi_id)}")

    def announce_poi_arrived(self, uav_id: str, poi_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} reached {self._format_poi_id(poi_id)}")

    def announce_poi_completed(self, uav_id: str, poi_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} completed {self._format_poi_id(poi_id)}")

    def announce_all_pois_completed(self) -> None:
        self.announce("All Points of Interest completed. Returning and landing.")

    def announce_mission_finished(self) -> None:
        self.announce("Mission completed successfully")

    def announce_fault_injected(self, uav_id: str, scenario: str) -> None:
        formatted_uav = self._format_uav_id(uav_id)
        formatted_scenario = scenario.replace("_", " ")
        self.announce(f"Fault injected: {formatted_uav} {formatted_scenario}.")

    def announce_relay_lost(self, uav_id: str) -> None:
        self.announce(f"Emergency: Relay {self._format_uav_id(uav_id)} lost. Initiating autonomous role reallocation.")

    def announce_relay_promoted(self, uav_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} promoted to active mesh relay.")

    def announce_surveyor_reassigned(self, uav_id: str) -> None:
        self.announce(f"{self._format_uav_id(uav_id)} re-assigned all remaining points of interest.")

    def announce_mesh_restored(self) -> None:
        self.announce("Fault recovery complete. Mesh restored.")

    def shutdown(self) -> None:
        self._running = False


# Module-level default announcer & helper
_default_announcer: Optional[VoiceAnnouncer] = None


def get_default_announcer(enabled: bool = True) -> VoiceAnnouncer:
    global _default_announcer
    if _default_announcer is None:
        _default_announcer = VoiceAnnouncer(enabled=enabled)
    elif enabled and not _default_announcer.enabled:
        _default_announcer.enable()
    return _default_announcer


def announce(text: str) -> None:
    """Module-level one-shot voice announcement helper."""
    get_default_announcer(enabled=True).announce(text)
