"""
RF Jamming Detection & Adaptive Frequency Hopping Module (Phase 3 in PUSHPAK Grand Challenge Stage 2).
Monitors Packet Error Rate (PER) per channel, scans for clear spectrum, and coordinates channel hops.
"""

from __future__ import annotations
import logging
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple


logger = logging.getLogger(__name__)


@dataclass
class JammingEvent:
    """
    RF jamming detection record on a specific channel.
    
    LIFECYCLE:
    1. Detector: Monitors Per-Channel PER (Packet Error Rate)
    2. Threshold: If PER > 30% on a channel, log jamming event
    3. Recovery: Hop to alternate channel, log recovery timestamp
    4. Analysis: Post-mission review of jamming pattern
    """
    event_id: str
    """Unique ID. Format: f'JAM_{node_id}_{timestamp_ms}'."""
    
    node_id: str
    """Node detecting jamming."""
    
    channel_freq_mhz: float
    """RF frequency experiencing jamming (2400-2483 MHz)."""
    
    detected_at_s: float
    """Timestamp when jamming first detected."""
    
    per_percent: float
    """Packet Error Rate observed (0.0-100.0)."""
    
    per_threshold_percent: float = 30.0
    """PER threshold for jamming declaration (typically 30.0)."""
    
    severity: str = "low"
    """'low' (PER 30-50%), 'medium' (50-80%), 'high' (>80%)."""
    
    hopped_to_channel_mhz: Optional[float] = None
    """New channel selected after hop (None if no hop attempted)."""
    
    recovery_at_s: Optional[float] = None
    """Timestamp when link quality restored (None if ongoing)."""
    
    duration_s: float = -1.0
    """Jamming duration in seconds (recovery_at - detected_at, or -1 if ongoing)."""


class RFResilienceManager:
    """
    RF spectrum resilience controller tracking PER, detecting jamming, and executing channel hops.
    """

    def __init__(self, node_id: str = "GCS", default_channel: int = 76, per_threshold_percent: float = 30.0):
        self.node_id = node_id
        self.current_rf_channel: int = default_channel
        self.per_threshold_percent: float = per_threshold_percent
        self.per_per_channel: Dict[int, float] = {ch: 0.0 for ch in range(0, 84)}
        self.jamming_events: List[JammingEvent] = []
        self.channel_hop_count: int = 0
        self.channel_scan_count: int = 0
        self.channels_used: Set[int] = {default_channel}
        self.pre_hop_pers: List[float] = []
        self.post_hop_pers: List[float] = []

    def monitor_packet_error_rate(
        self,
        packets_sent: int,
        packets_received: int,
        current_channel: int,
        now_s: Optional[float] = None
    ) -> float:
        """
        Calculate Per-Channel Packet Error Rate (PER) with exponential moving average (EMA).
        """
        if now_s is None:
            now_s = time.time()

        if packets_sent <= 0:
            per_instant = 0.0
        else:
            lost = max(0, packets_sent - packets_received)
            per_instant = (lost / float(packets_sent)) * 100.0

        per_old = self.per_per_channel.get(current_channel, 0.0)
        per_ema = 0.7 * per_old + 0.3 * per_instant
        self.per_per_channel[current_channel] = round(per_ema, 2)

        # Jamming declaration check
        if per_ema > self.per_threshold_percent:
            if per_ema > 80.0:
                severity = "high"
            elif per_ema >= 50.0:
                severity = "medium"
            else:
                severity = "low"

            event = JammingEvent(
                event_id=f"JAM_{self.node_id}_{int(now_s * 1000) % 100000}",
                node_id=self.node_id,
                channel_freq_mhz=2400.0 + current_channel,
                detected_at_s=now_s,
                per_percent=per_ema,
                per_threshold_percent=self.per_threshold_percent,
                severity=severity,
                hopped_to_channel_mhz=None,
                recovery_at_s=None,
                duration_s=-1.0
            )
            self.jamming_events.append(event)
            logger.warning("[RF] Jamming detected on CH %d (%.1f MHz): PER=%.1f%%, Severity=%s",
                           current_channel, event.channel_freq_mhz, per_ema, severity)
        else:
            logger.debug("[RF] CH %d monitored: PER=%.1f%% (Normal)", current_channel, per_ema)

        return per_ema

    def detect_clear_channel(
        self,
        scan_channels: Optional[List[int]] = None,
        scan_duration_ms: int = 100
    ) -> int:
        """
        Scan RF spectrum for clear channel via deterministic energy and utilization scoring.
        """
        self.channel_scan_count += 1
        if scan_channels is None:
            scan_channels = list(range(0, 84))

        candidates: List[Tuple[float, int]] = []
        for ch in scan_channels:
            if ch == self.current_rf_channel:
                continue

            per = self.per_per_channel.get(ch, 0.0)
            # Wi-Fi congestion penalty on channels 0-20
            congestion_penalty = 25.0 if ch < 20 else 0.0
            # Prefer 50-80 range (2.450 - 2.480 GHz)
            frequency_bonus = -10.0 if (50 <= ch <= 80) else 0.0

            score = per + congestion_penalty + frequency_bonus
            candidates.append((score, ch))

        candidates.sort(key=lambda x: (x[0], -x[1]))
        best_channel = candidates[0][1] if candidates else 76

        logger.info("[RF] Channel scan complete (%d scanned). Top candidates: %s -> Selected CH %d",
                    len(scan_channels), [c[1] for c in candidates[:3]], best_channel)
        return best_channel

    def execute_channel_hop(
        self,
        new_channel: int,
        reason: str = "jamming",
        now_s: Optional[float] = None
    ) -> bool:
        """
        Atomically hop to a new RF channel and resume communications.
        """
        if now_s is None:
            now_s = time.time()

        if not (0 <= new_channel <= 83):
            logger.warning("[RF] Invalid target channel %d (must be 0-83)", new_channel)
            return False

        old_channel = self.current_rf_channel
        old_per = self.per_per_channel.get(old_channel, 0.0)
        self.pre_hop_pers.append(old_per)

        # Update ongoing jamming events
        if reason == "jamming":
            for event in reversed(self.jamming_events):
                if event.channel_freq_mhz == (2400.0 + old_channel) and event.recovery_at_s is None:
                    event.hopped_to_channel_mhz = 2400.0 + new_channel
                    event.recovery_at_s = now_s
                    event.duration_s = max(0.0, now_s - event.detected_at_s)
                    break

        self.current_rf_channel = new_channel
        self.channels_used.add(new_channel)
        self.channel_hop_count += 1
        new_per = self.per_per_channel.get(new_channel, 0.0)
        self.post_hop_pers.append(new_per)

        logger.info("[RF] Channel hop executed: CH %d (%.1f MHz) -> CH %d (%.1f MHz) [Reason: %s, HopCount: %d]",
                    old_channel, 2400.0 + old_channel, new_channel, 2400.0 + new_channel, reason, self.channel_hop_count)
        return True


# Global default instance for convenience
_default_rf_resilience = RFResilienceManager()

def monitor_packet_error_rate(
    packets_sent: int,
    packets_received: int,
    current_channel: int,
    now_s: Optional[float] = None
) -> float:
    return _default_rf_resilience.monitor_packet_error_rate(packets_sent, packets_received, current_channel, now_s)

def detect_clear_channel(
    scan_channels: Optional[List[int]] = None,
    scan_duration_ms: int = 100
) -> int:
    return _default_rf_resilience.detect_clear_channel(scan_channels, scan_duration_ms)

def execute_channel_hop(
    new_channel: int,
    reason: str = "jamming",
    now_s: Optional[float] = None
) -> bool:
    return _default_rf_resilience.execute_channel_hop(new_channel, reason, now_s)
