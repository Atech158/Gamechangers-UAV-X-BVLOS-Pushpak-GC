"""
Command Parser for UAV-X Disturbance Injection Framework.
Parses interactive operator commands, CLI options, JSON/YAML dictionaries,
and scheduled disturbance scenario definitions into typed DisturbanceRequest objects.
"""

from __future__ import annotations
import re
import shlex
import uuid
import logging
from typing import Dict, List, Optional, Any, Tuple

from uavx.disturbance.models import DisturbanceType, DisturbanceRequest, DisturbanceErrorCode

logger = logging.getLogger(__name__)


class DisturbanceCommandParser:
    """
    Standardized parser and normalizer for disturbance commands.
    """

    @staticmethod
    def parse_time_s(val: Any) -> float:
        """Parse time strings like '120s', '30.5', '1.5m' into seconds float."""
        if isinstance(val, (int, float)):
            return float(val)
        s = str(val).strip().lower()
        if s.endswith("ms"):
            return float(s[:-2]) / 1000.0
        elif s.endswith("s"):
            return float(s[:-1])
        elif s.endswith("m") or s.endswith("min"):
            s_clean = re.sub(r"[a-z]+", "", s)
            return float(s_clean) * 60.0
        return float(s)

    @staticmethod
    def parse_rate(val: Any) -> float:
        """Parse packet loss rates like '20%', '0.2', '50' into fractional float 0.0-1.0."""
        if isinstance(val, (int, float)):
            f = float(val)
            return f / 100.0 if f > 1.0 else f
        s = str(val).strip()
        if s.endswith("%"):
            return float(s[:-1]) / 100.0
        f = float(s)
        return f / 100.0 if f > 1.0 else f

    @staticmethod
    def normalize_link_name(link_str: str) -> str:
        """
        Normalize link identifiers like 'uav3-gcs', 'UAV_3-GCS_0', 'uav1-uav2'
        into canonical uppercase form 'UAV_3-GCS_0' or 'UAV_1-UAV_2'.
        """
        raw = link_str.strip().upper().replace(" ", "")
        # Replace shorthand like UAV3 -> UAV_3
        raw = re.sub(r"\bUAV(\d+)\b", r"UAV_\1", raw)
        raw = re.sub(r"\bGCS\b", r"GCS_0", raw)
        # Handle delimiters like '-' or ':' or '<->'
        parts = re.split(r"[-:<>]", raw)
        parts = [p for p in parts if p]
        if len(parts) == 2:
            p1, p2 = parts[0], parts[1]
            p1 = re.sub(r"\bUAV(\d+)\b", r"UAV_\1", p1)
            p2 = re.sub(r"\bUAV(\d+)\b", r"UAV_\1", p2)
            if p1 == "GCS":
                p1 = "GCS_0"
            if p2 == "GCS":
                p2 = "GCS_0"
            return f"{p1}-{p2}"
        elif len(parts) == 1:
            # Single node target for outage (e.g. UAV_3)
            return parts[0]
        return raw

    @staticmethod
    def normalize_uav_id(uav_str: str) -> str:
        """Normalize 'uav3', '3', 'UAV_3' to 'UAV_3'."""
        s = str(uav_str).strip().upper()
        if s.isdigit():
            return f"UAV_{s}"
        if re.match(r"^UAV\d+$", s):
            return f"UAV_{s[3:]}"
        return s

    @classmethod
    def parse_command_line(cls, cmd_line: str, default_event_id: Optional[str] = None) -> DisturbanceRequest:
        """
        Parse a single command line string into a DisturbanceRequest.
        Examples:
          /UAV-fail-3 --mode sudden --at 120s
          /uav-failure --uav UAV_3 --mode sudden
          /COMMS-outage --link uav3-gcs --duration 30s --at 15s
          /PACKET-loss --link uav3-gcs --rate 20% --duration 60s
          /EMERGENCY-task --poi E1 --x 750 --y 320 --priority 10 --at 45s
        """
        raw_cmd = cmd_line.strip()
        if not raw_cmd:
            raise ValueError("Empty disturbance command line")

        # Normalize leading slashes
        tokens = shlex.split(raw_cmd)
        if not tokens:
            raise ValueError("Empty command tokens")

        verb = tokens[0].lstrip("/").lower()
        args = tokens[1:]

        # Extract flags
        kv: Dict[str, str] = {}
        i = 0
        while i < len(args):
            token = args[i]
            if token.startswith("--"):
                key = token.lstrip("-").lower()
                if i + 1 < len(args) and not args[i + 1].startswith("--"):
                    kv[key] = args[i + 1]
                    i += 2
                else:
                    kv[key] = "true"
                    i += 1
            else:
                i += 1

        event_id = kv.get("id") or default_event_id or f"dist_{uuid.uuid4().hex[:8]}"
        sched_time_s = cls.parse_time_s(kv.get("at", 0.0))

        # 1. UAV FAILURE
        # Matches /uav-fail-3, /uav-failure, /fail-uav-3
        match_fail_num = re.match(r"^(?:uav[-_]?fail[-_]?(\d+)|fail[-_]?uav[-_]?(\d+))$", verb)
        if match_fail_num:
            uav_num = match_fail_num.group(1) or match_fail_num.group(2)
            target = f"UAV_{uav_num}"
            mode = kv.get("mode", "sudden").lower()
            return DisturbanceRequest(
                event_id=event_id,
                disturbance_type=DisturbanceType.UAV_FAILURE,
                target=target,
                params={"mode": mode},
                scheduled_time_s=sched_time_s,
                raw_command=raw_cmd,
            )
        elif verb in ("uav-failure", "uav_failure", "uav-fail", "fail-uav"):
            target = cls.normalize_uav_id(kv.get("uav", kv.get("target", "UAV_1")))
            mode = kv.get("mode", "sudden").lower()
            return DisturbanceRequest(
                event_id=event_id,
                disturbance_type=DisturbanceType.UAV_FAILURE,
                target=target,
                params={"mode": mode},
                scheduled_time_s=sched_time_s,
                raw_command=raw_cmd,
            )

        # 2. COMMS OUTAGE
        elif verb in ("comms-outage", "comms_outage", "comm-outage", "outage", "link-outage"):
            target = cls.normalize_link_name(kv.get("link", kv.get("target", kv.get("uav", "UAV_1-GCS_0"))))
            dur_s = cls.parse_time_s(kv.get("duration", kv.get("dur", 30.0)))
            return DisturbanceRequest(
                event_id=event_id,
                disturbance_type=DisturbanceType.COMMS_OUTAGE,
                target=target,
                params={"duration_s": dur_s},
                scheduled_time_s=sched_time_s,
                raw_command=raw_cmd,
            )

        # 3. PACKET LOSS
        elif verb in ("packet-loss", "packet_loss", "pkt-loss", "loss"):
            target = cls.normalize_link_name(kv.get("link", kv.get("target", kv.get("uav", "UAV_1-GCS_0"))))
            rate = cls.parse_rate(kv.get("rate", kv.get("loss_rate", 0.20)))
            dur_s = cls.parse_time_s(kv.get("duration", kv.get("dur", 60.0)))
            return DisturbanceRequest(
                event_id=event_id,
                disturbance_type=DisturbanceType.PACKET_LOSS,
                target=target,
                params={"rate": rate, "duration_s": dur_s},
                scheduled_time_s=sched_time_s,
                raw_command=raw_cmd,
            )

        # 4. EMERGENCY TASK
        elif verb in ("emergency-task", "emergency_task", "task", "poi", "emergent-poi"):
            poi_id = kv.get("poi", kv.get("id", f"EMG_{uuid.uuid4().hex[:4].upper()}"))
            x = float(kv.get("x", 500.0))
            y = float(kv.get("y", 500.0))
            priority = int(kv.get("priority", 10))
            dwell_s = cls.parse_time_s(kv.get("dwell", 3.0))
            packets = int(kv.get("packets", 30))
            alt_m = float(kv.get("alt", 20.0))
            return DisturbanceRequest(
                event_id=event_id,
                disturbance_type=DisturbanceType.EMERGENCY_TASK,
                target=poi_id,
                params={
                    "provenance": kv.get("provenance"),
                    "poi_id": poi_id,
                    "local_x_m": x,
                    "local_y_m": y,
                    "relative_altitude_m": alt_m,
                    "priority": priority,
                    "dwell_time_s": dwell_s,
                    "payload_packets": packets,
                },
                scheduled_time_s=sched_time_s,
                raw_command=raw_cmd,
            )

        else:
            raise ValueError(f"Unknown disturbance command verb: '{verb}'")

    @classmethod
    def parse_dict(cls, data: Dict[str, Any], default_event_id: Optional[str] = None) -> DisturbanceRequest:
        """Parse a dictionary representation of a disturbance."""
        d_type_raw = str(data.get("type", data.get("disturbance_type", ""))).upper().strip()
        if d_type_raw in ("UAV_FAILURE", "FAILURE", "UAV_FAIL", "KILL"):
            dtype = DisturbanceType.UAV_FAILURE
            target = cls.normalize_uav_id(data.get("target", data.get("uav_id", data.get("uav", "UAV_1"))))
        elif d_type_raw in ("COMMS_OUTAGE", "OUTAGE", "LINK_OUTAGE", "COMM_OUTAGE"):
            dtype = DisturbanceType.COMMS_OUTAGE
            target = cls.normalize_link_name(data.get("target", data.get("link", "UAV_1-GCS_0")))
        elif d_type_raw in ("PACKET_LOSS", "LOSS", "PKT_LOSS"):
            dtype = DisturbanceType.PACKET_LOSS
            target = cls.normalize_link_name(data.get("target", data.get("link", "UAV_1-GCS_0")))
        elif d_type_raw in ("EMERGENCY_TASK", "TASK", "POI", "EMERGENT_POI"):
            dtype = DisturbanceType.EMERGENCY_TASK
            target = str(data.get("target", data.get("poi_id", data.get("id", "E1"))))
        else:
            raise ValueError(f"Invalid disturbance type: '{d_type_raw}'")

        event_id = str(data.get("event_id", data.get("id", default_event_id or f"dist_{uuid.uuid4().hex[:8]}")))
        sched_time_s = cls.parse_time_s(data.get("scheduled_time_s", data.get("at", data.get("trigger_time_s", 0.0))))

        params = dict(data.get("params", {}))
        # Merge top-level params if present
        for k in ("mode", "duration_s", "duration", "rate", "loss_rate", "local_x_m", "x", "local_y_m", "y",
                  "priority", "dwell_time_s", "dwell", "payload_packets", "packets", "relative_altitude_m", "alt"):
            if k in data and k not in params:
                params[k] = data[k]

        # Normalize duration and rate in params
        if "duration" in params and "duration_s" not in params:
            params["duration_s"] = cls.parse_time_s(params.pop("duration"))
        elif "duration_s" in params:
            params["duration_s"] = cls.parse_time_s(params["duration_s"])

        if "loss_rate" in params and "rate" not in params:
            params["rate"] = cls.parse_rate(params.pop("loss_rate"))
        elif "rate" in params:
            params["rate"] = cls.parse_rate(params["rate"])

        if dtype == DisturbanceType.EMERGENCY_TASK:
            params["poi_id"] = target
            if "x" in params and "local_x_m" not in params:
                params["local_x_m"] = float(params.pop("x"))
            if "y" in params and "local_y_m" not in params:
                params["local_y_m"] = float(params.pop("y"))
            if "priority" in params:
                params["priority"] = int(params["priority"])

        return DisturbanceRequest(
            event_id=event_id,
            disturbance_type=dtype,
            target=target,
            params=params,
            scheduled_time_s=sched_time_s,
            raw_command=str(data),
        )

    @classmethod
    def parse_multiple(cls, source: str | List[Any] | Dict[str, Any]) -> List[DisturbanceRequest]:
        """
        Parse multi-command input strings (semicolon/newline separated), JSON/YAML lists, or dicts.
        """
        requests: List[DisturbanceRequest] = []
        if isinstance(source, list):
            for idx, item in enumerate(source):
                if isinstance(item, dict):
                    requests.append(cls.parse_dict(item, default_event_id=f"dist_{idx+1:03d}"))
                elif isinstance(item, str):
                    requests.append(cls.parse_command_line(item, default_event_id=f"dist_{idx+1:03d}"))
        elif isinstance(source, dict):
            # Check if there is an 'events' or 'disturbances' list key
            if "disturbances" in source and isinstance(source["disturbances"], list):
                return cls.parse_multiple(source["disturbances"])
            if "events" in source and isinstance(source["events"], list):
                return cls.parse_multiple(source["events"])
            requests.append(cls.parse_dict(source))
        elif isinstance(source, str):
            lines = [l.strip() for l in re.split(r"[;\n]", source) if l.strip()]
            for idx, line in enumerate(lines):
                requests.append(cls.parse_command_line(line, default_event_id=f"dist_{idx+1:03d}"))
        return requests
