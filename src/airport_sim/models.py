"""数据模型:Scenario / Hangar / Apron / Runway / Channel / AircraftSpec / Plane。"""
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class AircraftSpec:
    name: str
    length: float
    width: float
    service_time: float
    takeoff_interval: float
    runway_occupancy: float
    taxi_speed: float
    takeoff_roll_distance: float
    description: str = ""

    @property
    def footprint(self):
        return self.length * self.width


@dataclass
class Hangar:
    name: str
    position_latlon: list
    polygon_latlon: list
    capacity: int
    aircraft_type: str
    aircraft_count: int


@dataclass
class Apron:
    name: str
    polygon_latlon: list
    polygon_xy: list = field(default_factory=list)
    centroid_xy: list = field(default_factory=list)
    bounds: dict = field(default_factory=dict)
    area_m2: float = 0.0
    crew_count: int = 4
    avg_height: float = 0.0

    def __post_init__(self):
        from .geo import polygon_centroid, polygon_bounds, polygon_area_m2
        if self.polygon_xy:
            self.centroid_xy = polygon_centroid(self.polygon_xy)
            self.bounds = polygon_bounds(self.polygon_xy)
            self.area_m2 = polygon_area_m2(self.polygon_xy)


@dataclass
class Runway:
    name: str
    polygon_latlon: list
    polygon_xy: list = field(default_factory=list)
    bounds: dict = field(default_factory=dict)
    length_m: float = 0.0
    width_m: float = 0.0

    def __post_init__(self):
        from .geo import polygon_bounds, edge_vector_and_length
        if self.polygon_xy:
            self.bounds = polygon_bounds(self.polygon_xy)
            _, l1, _, l2 = edge_vector_and_length(self.polygon_xy)
            self.length_m = max(l1, l2)
            self.width_m = min(l1, l2)


@dataclass
class Channel:
    name: str
    route_latlon: list
    route_xy: list = field(default_factory=list)
    length_m: float = 0.0
    capacity: int = 2

    def __post_init__(self):
        from .geo import path_length_m
        if self.route_xy:
            self.length_m = path_length_m(self.route_xy)


@dataclass
class Scenario:
    name: str
    start_time: str
    end_time: str
    duration_sec: float
    hangars: list = field(default_factory=list)
    aprons: list = field(default_factory=list)
    runways: list = field(default_factory=list)
    channels: list = field(default_factory=list)
    ref_lat: float = 25.615


@dataclass
class Plane:
    id: int
    aircraft_type: str
    spec: AircraftSpec

    state: str = "hangar"
    apron_name: Optional[str] = None
    slot_x: float = 0.0
    slot_y: float = 0.0
    slot_row: int = 0
    slot_col: int = 0

    tow_batch: int = 0
    depart_time: float = 0.0
    arrive_apron_time: float = 0.0
    unload_point: list = field(default_factory=list)
    apron_taxi_time: float = 0.0
    arrive_slot_time: float = 0.0
    service_start_time: float = 0.0
    service_end_time: float = 0.0
    service_queue_wait: float = 0.0
    ready_time: float = 0.0

    takeoff_time: float = 0.0
    runway_id: Optional[str] = None
    channel_name: Optional[str] = None
    wait_time: float = 0.0
    departed: bool = False

    # 模块B 调度细节
    apron_taxi_dist: float = 0.0
    channel_entry_time: float = 0.0
    channel_exit_time: float = 0.0
    channel_taxi_time: float = 0.0
    channel_taxi_dist: float = 0.0
    arrive_runway_time: float = 0.0
    runway_wait_time: float = 0.0
