#!/usr/bin/env python3
"""
Multi-Track GPS Auto-Detection & Start/Finish Gate Manager for PiDAQ
====================================================================
Loads SoCal / California circuit definitions from `tracks.json`, automatically
detects the active circuit by GPS proximity (including multi-track complexes
like Willow Springs where Streets of Willow and Big Willow share the same site),
determines CW vs CCW direction from GPS heading, and fires clean lap beacons.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def haversine_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two WGS84 lat/lon points."""
    r = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlam = math.radians(lon2 - lon1)
    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2.0) ** 2
    )
    return r * 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def _angular_diff_deg(a: float, b: float) -> float:
    """Smallest absolute difference between two compass headings in degrees [0, 180]."""
    return abs(((a - b + 180.0) % 360.0) - 180.0)


@dataclass
class TrackConfig:
    id: str
    name: str
    sf_lat: float
    sf_lon: float
    gate_radius_m: float = 20.0
    min_lap_s: float = 45.0
    detect_radius_m: float = 3000.0
    cw_heading_deg: Optional[float] = None
    ccw_heading_deg: Optional[float] = None

    def direction_label(self, heading_deg: Optional[float]) -> Optional[str]:
        if heading_deg is None:
            return None
        cw_err = _angular_diff_deg(heading_deg, self.cw_heading_deg) if self.cw_heading_deg is not None else 999.0
        ccw_err = _angular_diff_deg(heading_deg, self.ccw_heading_deg) if self.ccw_heading_deg is not None else 999.0
        if cw_err <= 60.0 and cw_err < ccw_err:
            return "CW"
        if ccw_err <= 60.0 and ccw_err < cw_err:
            return "CCW"
        return None


DEFAULT_TRACKS_PATH = Path(__file__).resolve().parent / "tracks.json"


def load_tracks(path: Optional[Path] = None) -> Tuple[List[TrackConfig], str]:
    """Load track definitions from JSON. Falls back to Streets of Willow if missing."""
    p = Path(path) if path else DEFAULT_TRACKS_PATH
    if p.exists():
        try:
            raw = json.loads(p.read_text(encoding="utf-8"))
            tracks = [
                TrackConfig(
                    id=t["id"],
                    name=t["name"],
                    sf_lat=float(t["sf_lat"]),
                    sf_lon=float(t["sf_lon"]),
                    gate_radius_m=float(t.get("gate_radius_m", 20.0)),
                    min_lap_s=float(t.get("min_lap_s", 45.0)),
                    detect_radius_m=float(t.get("detect_radius_m", 3000.0)),
                    cw_heading_deg=float(t["cw_heading_deg"]) if t.get("cw_heading_deg") is not None else None,
                    ccw_heading_deg=float(t["ccw_heading_deg"]) if t.get("ccw_heading_deg") is not None else None,
                )
                for t in raw.get("tracks", [])
            ]
            if tracks:
                return tracks, raw.get("default_track_id", tracks[0].id)
        except Exception:
            pass

    fallback = TrackConfig(
        id="streets_of_willow",
        name="Streets of Willow",
        sf_lat=34.872250,
        sf_lon=-118.263889,
        gate_radius_m=18.0,
        min_lap_s=45.0,
        detect_radius_m=3000.0,
        cw_heading_deg=90.0,
        ccw_heading_deg=270.0,
    )
    return [fallback], fallback.id


class TrackDetector:
    """
    Auto-detects the active circuit from GPS fixes and triggers Start/Finish beacons.
    Supports multi-track complexes (e.g. Willow Springs: Streets vs Big Willow) by
    monitoring all gates within `detect_radius_m` and locking onto whichever gate is
    crossed first.
    """

    def __init__(
        self,
        tracks_path: Optional[Path] = None,
        forced_track_id: Optional[str] = None,
        fallback_venue: str = "Streets of Willow",
    ):
        self.tracks, default_id = load_tracks(tracks_path)
        self.forced_track: Optional[TrackConfig] = None
        if forced_track_id and forced_track_id.lower() != "auto":
            for t in self.tracks:
                if t.id.lower() == forced_track_id.lower() or t.name.lower() == forced_track_id.lower():
                    self.forced_track = t
                    break

        self.default_track = next((t for t in self.tracks if t.id == default_id), self.tracks[0])
        self.active_track: Optional[TrackConfig] = self.forced_track
        self.locked_by_gate: bool = self.forced_track is not None
        self.direction: Optional[str] = None
        self.fallback_venue = fallback_venue
        self._in_gate: Dict[str, bool] = {}

    @property
    def venue_name(self) -> str:
        if self.active_track is None:
            return self.fallback_venue
        if self.direction and self.active_track.cw_heading_deg is not None and self.active_track.ccw_heading_deg is not None:
            return f"{self.active_track.name} ({self.direction})"
        return self.active_track.name

    def update(
        self,
        lat: float,
        lon: float,
        current_lap_time: float,
        heading_deg: Optional[float] = None,
        speed_kmh: float = 0.0,
    ) -> Tuple[int, Optional[TrackConfig], bool]:
        """
        Process a valid GPS fix.
        Returns `(beacon, active_track, venue_changed)`.
        """
        if lat == 0.0 and lon == 0.0:
            return 0, self.active_track, False

        prev_venue = self.venue_name

        # Determine which candidate track gates to evaluate
        if self.locked_by_gate and self.active_track is not None:
            candidates = [self.active_track]
        else:
            nearby: List[Tuple[float, TrackConfig]] = []
            for t in self.tracks:
                dist = haversine_distance(lat, lon, t.sf_lat, t.sf_lon)
                if dist <= t.detect_radius_m:
                    nearby.append((dist, t))
            if not nearby:
                return 0, self.active_track, False
            nearby.sort(key=lambda pair: pair[0])
            candidates = [t for _, t in nearby]
            # Auto-select nearest track immediately by proximity (still allows gate lock override)
            self.active_track = candidates[0]

        beacon = 0
        for t in candidates:
            dist = haversine_distance(lat, lon, t.sf_lat, t.sf_lon)
            if dist <= t.gate_radius_m:
                was_in = self._in_gate.get(t.id, False)
                self._in_gate[t.id] = True
                if not self.locked_by_gate:
                    self.active_track = t
                    self.locked_by_gate = True
                if speed_kmh >= 15.0 and heading_deg is not None:
                    d = t.direction_label(heading_deg)
                    if d:
                        self.direction = d
                if not was_in and current_lap_time >= t.min_lap_s:
                    beacon = 1
                    break
            else:
                self._in_gate[t.id] = False

        venue_changed = self.venue_name != prev_venue
        return beacon, self.active_track, venue_changed
