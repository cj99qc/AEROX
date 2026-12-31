"""Small synthetic RGB cameras and optical-frame measurements for simulation."""
from __future__ import annotations

from dataclasses import dataclass
from math import atan, isfinite, pi
import random

from aerox_core.geometry import StampedTransform, quaternion_from_yaw_pitch_roll


WIDTH, HEIGHT, FOCAL_PX = 64, 48, 32.0
RANGE_STD_M = 0.02
MIN_HEIGHT_M, MAX_HEIGHT_M = 0.05, 10.0


@dataclass(frozen=True)
class RGBFrame:
    """RGB8, row-major. The principal point is at the image centre."""

    width: int
    height: int
    rgb: bytes
    focal_px: float = FOCAL_PX

    def __post_init__(self) -> None:
        if (self.width < 1 or self.height < 1 or len(self.rgb) != 3 * self.width * self.height
                or not isfinite(self.focal_px) or self.focal_px <= 0):
            raise ValueError("invalid RGB frame or focal length")


def nadir_transform(timestamp: float, yaw_rad: float = 0.0) -> StampedTransform:
    """Rotate optical right/down/forward to ENU at the given image stamp."""
    return StampedTransform("belly_optical", "ENU", timestamp, (0.0, 0.0, 0.0),
                            quaternion_from_yaw_pitch_roll(yaw_rad, 0.0, pi))


@dataclass(frozen=True)
class LandingObservation:
    timestamp: float
    frame: RGBFrame | None
    range_m: float | None
    offset_m: tuple[float, float] | None
    blocked: bool
    # Packed symmetric matrix (east variance, cross covariance, north variance).
    covariance_m2: tuple[float, float, float] | None = None

    @property
    def valid(self) -> bool:
        return self.offset_m is not None and self.range_m is not None


def _palette(rng: random.Random, visibility: float, colors: tuple) -> list[bytes]:
    # A frame shares an exposure setting. Haze pushes all channels towards grey.
    exposure = rng.uniform(0.83, 1.07)
    return [bytes(round(128 + visibility * (c * exposure - 128)) for c in color)
            for color in colors]


def belly_frame(east_m: float, north_m: float, height_m: float, *,
                blocked: bool, visibility: float, rng: random.Random) -> RGBFrame | None:
    """Render a green cross, white landing ring and an optional red obstruction."""
    if (not all(map(isfinite, (east_m, north_m, height_m, visibility)))
            or not 0 <= visibility <= 1 or height_m < 0.01 or not isinstance(blocked, bool)):
        return None
    ground, ring, marker, box, shadow, glare = _palette(rng, visibility, (
        (63, 71, 69), (216, 216, 216), (20, 226, 72), (228, 36, 20),
        (30, 36, 34), (235, 235, 226)))
    scale = FOCAL_PX / height_m
    u, v = scale * east_m, -scale * north_m
    distortion = 1 + 0.012 * (u * u + v * v) / FOCAL_PX ** 2
    u = WIDTH / 2 + u * distortion + rng.uniform(-0.25, 0.25)
    v = HEIGHT / 2 + v * distortion + rng.uniform(-0.25, 0.25)
    glare_x = rng.randrange(WIDTH)
    shadow_x = rng.randrange(WIDTH // 2)
    half_width, arm = max(0.55, 0.009 * scale), max(1.55, 0.32 * scale)
    box_half_width = max(1.5, 0.15 * scale)
    inner, outer = (0.38 * scale) ** 2, (0.43 * scale) ** 2
    horizontal = [abs(col + 0.5 - u) for col in range(WIDTH)]
    pixels = []
    for row in range(HEIGHT):
        y = abs(row + 0.5 - v)
        for col, x in enumerate(horizontal):
            if blocked and x <= box_half_width and y <= box_half_width:
                pixel = box
            elif (x <= half_width and y <= arm) or (y <= half_width and x <= arm):
                pixel = marker
            elif inner <= x * x + y * y <= outer:
                pixel = ring
            elif (col - glare_x) ** 2 + (row - 5) ** 2 < 10:
                pixel = glare
            else:
                pixel = shadow if col + row // 3 < shadow_x else ground
            pixels.append(pixel)
    return RGBFrame(WIDTH, HEIGHT, b"".join(pixels))


def front_frame(distance_m: float, speed_m_s: float, visibility: float,
                rng: random.Random) -> RGBFrame | None:
    """View a one-metre box on the central depth ray, with horizontal motion blur."""
    if (not all(map(isfinite, (distance_m, speed_m_s, visibility)))
            or distance_m < 0.01 or not 0 <= visibility <= 1):
        return None
    sky, ground, box = _palette(rng, visibility, ((110, 179, 229), (80, 91, 64), (218, 83, 34)))
    radius = min(WIDTH // 2, round(0.5 * FOCAL_PX / distance_m))
    blur = min(5, round(abs(speed_m_s) * 0.02 * FOCAL_PX / distance_m))
    rows = []
    for row in range(HEIGHT):
        background = sky if row < HEIGHT // 2 else ground
        if abs(row - HEIGHT // 2) > radius or not radius:
            rows.append(background * WIDTH)
            continue
        line = [box if abs(col - WIDTH // 2) <= radius else background for col in range(WIDTH)]
        if blur:
            line = [bytes(sum(channel) // len(channel) for channel in zip(
                *line[max(0, i - blur):i + blur + 1])) for i in range(WIDTH)]
        rows.append(b"".join(line))
    return RGBFrame(WIDTH, HEIGHT, b"".join(rows))


@dataclass(frozen=True)
class ObstacleDetection:
    """Coarse front-camera detection in the camera's horizontal plane."""
    range_m: float
    bearing_rad: float
    kind: str


def urban_front_frame(objects: tuple[tuple[float, float, str], ...]) -> RGBFrame:
    """Render compact colored obstacle blobs from (forward, lateral, kind).

    This low-resolution synthetic renderer is for CPU algorithm development;
    callers must not interpret it as a photorealistic camera model.
    """
    palette = {"person": (235, 30, 30), "car": (30, 70, 235), "tree": (30, 220, 50)}
    pixels = [bytes((92, 126, 156))] * (WIDTH * HEIGHT)
    for forward, lateral, kind in objects:
        if kind not in palette or forward <= .1:
            continue
        u = round(WIDTH / 2 + FOCAL_PX * lateral / forward)
        radius = max(1, min(12, round(FOCAL_PX * .45 / forward)))
        v = HEIGHT // 2
        color = bytes(palette[kind])
        for row in range(max(0,v-radius),min(HEIGHT,v+radius+1)):
            for col in range(max(0,u-radius),min(WIDTH,u+radius+1)):
                if (col-u)**2 + (row-v)**2 <= radius*radius:
                    pixels[row*WIDTH+col] = color
    return RGBFrame(WIDTH, HEIGHT, b"".join(pixels))


def urban_front_depth(objects: tuple[tuple[float, float, str], ...]) -> tuple[float | None, ...]:
    """Render a sparse synthetic depth image aligned with ``urban_front_frame``."""
    depth: list[float | None] = [None] * (WIDTH * HEIGHT)
    for forward,lateral,kind in objects:
        if kind not in {"person","car","tree"} or forward <= .1: continue
        u=round(WIDTH/2+FOCAL_PX*lateral/forward)
        radius=max(1,min(12,round(FOCAL_PX*.45/forward)))
        v=HEIGHT//2
        for row in range(max(0,v-radius),min(HEIGHT,v+radius+1)):
            for col in range(max(0,u-radius),min(WIDTH,u+radius+1)):
                if (col-u)**2+(row-v)**2<=radius*radius:
                    index=row*WIDTH+col
                    if depth[index] is None or forward<depth[index]: depth[index]=forward
    return tuple(depth)


def detect_urban_obstacles(frame: RGBFrame, depth_m: tuple[float | None, ...] | None = None
                           ) -> tuple[ObstacleDetection, ...]:
    """Find separate colored blobs and estimate range from aligned depth when available."""
    if depth_m is not None and len(depth_m) != frame.width*frame.height:
        raise ValueError("depth image dimensions must match RGB frame")
    colors = {(235,30,30): "person", (30,70,235): "car", (30,220,50): "tree"}
    labels={color:kind for color,kind in colors.items()}
    mask={color:set() for color in colors}
    for i in range(0,len(frame.rgb),3):
        color=tuple(frame.rgb[i:i+3])
        if color in mask:
            mask[color].add(i//3)
    output=[]
    diameter={"person":.7,"car":2.4,"tree":1.6}
    for color,remaining in mask.items():
        kind=labels[color]
        while remaining:
            first=remaining.pop(); stack=[first]; cols=[]; pixels=[]
            while stack:
                index=stack.pop(); row,col=divmod(index,frame.width)
                cols.append(col); pixels.append(index)
                for rr in range(max(0,row-1),min(frame.height,row+2)):
                    for cc in range(max(0,col-1),min(frame.width,col+2)):
                        neighbor=rr*frame.width+cc
                        if neighbor in remaining:
                            remaining.remove(neighbor); stack.append(neighbor)
            centre=sum(cols)/len(cols)
            width=max(cols)-min(cols)+1
            depths=[depth_m[index] for index in pixels if depth_m is not None and depth_m[index] is not None]
            range_est=(sorted(depths)[len(depths)//2] if depths else FOCAL_PX*diameter[kind]/width)
            bearing=atan((centre-frame.width/2)/FOCAL_PX)
            output.append(ObstacleDetection(range_est,bearing,kind))
    output.sort(key=lambda item:(item.range_m,item.kind,item.bearing_rad))
    return tuple(output)


def _cross_centre(histogram: list[int], perpendicular_peak: int) -> float | None:
    """Reject a clipped stripe, a solid rectangle or multiple disconnected peaks."""
    peak = max(histogram)
    indices = [i for i, count in enumerate(histogram) if count == peak]
    if (peak < 3 or len(indices) >= perpendicular_peak
            or indices[0] == 0 or indices[-1] == len(histogram) - 1
            or len(indices) != indices[-1] - indices[0] + 1):
        return None
    return (indices[0] + indices[-1] + 1 - len(histogram)) / 2


def observe_pad(frame: RGBFrame | None, range_m: float | None, timestamp: float, *,
                transform: StampedTransform | None, range_timestamp: float,
                max_skew_s: float = 0.03, range_variance: float = RANGE_STD_M**2
                ) -> LandingObservation:
    """Detect by colour and row/column support using only the delivered data."""
    if not isfinite(max_skew_s) or max_skew_s < 0:
        raise ValueError("invalid range synchronization tolerance")
    if range_m is not None and (not isfinite(range_m) or range_m <= 0
                                or not isfinite(range_variance) or range_variance < 0):
        range_m = None
    if frame is None:
        return LandingObservation(timestamp, frame, range_m, None, False)
    rows, cols = [0] * frame.height, [0] * frame.width
    red = 0
    for i in range(0, len(frame.rgb), 3):
        r, g, b = frame.rgb[i:i + 3]
        if g - max(r, b) > 72:
            row, col = divmod(i // 3, frame.width)
            rows[row] += 1
            cols[col] += 1
        elif r - max(g, b) > 72:
            red += 1
    offset = covariance = None
    if (range_m is not None and transform is not None and transform.timestamp == timestamp
            and transform.source_frame == "belly_optical" and transform.target_frame == "ENU"
            and transform.clock_domain == "simulation" and 0 <= range_timestamp < float("inf")
            and abs(timestamp - range_timestamp) <= max_skew_s
            and transform.apply_vector((0, 0, 1))[2] < -0.999999):
        u, v = _cross_centre(cols, max(rows)), _cross_centre(rows, max(cols))
        if u is not None and v is not None:
            scale = range_m / frame.focal_px
            east, north, _ = transform.apply_vector((u * scale, v * scale, range_m))
            offset = east, north
            # Independent rounding and image jitter, plus one shared range error.
            pixel_term = scale * scale * (1 / 12 + 0.25**2 / 3)
            a, b = east / range_m, north / range_m
            covariance = (pixel_term + a*a*range_variance, a*b*range_variance,
                          pixel_term + b*b*range_variance)
    return LandingObservation(timestamp, frame, range_m, offset, red >= 3, covariance)


def landing_observation(east_m: float, north_m: float, height_m: float, *,
                        blocked: bool = False, visibility: float = 1.0,
                        seed: int = 42, timestamp: float = 0.0) -> LandingObservation:
    """Sample once. Inputs are pad minus aircraft in ENU and height above pad."""
    rng = random.Random(seed)
    frame = belly_frame(east_m, north_m, height_m, blocked=blocked,
                        visibility=visibility, rng=rng)
    distance = None
    if MIN_HEIGHT_M <= height_m <= MAX_HEIGHT_M:
        distance = height_m + rng.gauss(0, RANGE_STD_M)
    transform = nadir_transform(timestamp) if isfinite(timestamp) and timestamp >= 0 else None
    return observe_pad(frame, distance, timestamp, transform=transform,
                       range_timestamp=timestamp)
