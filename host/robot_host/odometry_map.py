"""Dữ liệu và phép biến đổi cho bản đồ odometry X-Y.

Module này không phụ thuộc Tkinter để dễ kiểm thử và tái sử dụng:
- TrajectoryHistory: lịch sử pose có giới hạn, lấy mẫu, thống kê, reset trail.
- MapViewport: chuyển đổi world (mét) ↔ screen (pixel), zoom/pan/fit.
"""

import math
from collections import deque, namedtuple


# +x là chiều tiến của robot (khớp kinematics/odometry sau khi sửa dấu encoder),
# nên mũi robot vẽ trùng chiều +x, không cần bù 180°.
MAP_HEADING_OFFSET_DEG = 0.0


TrajectoryPoint = namedtuple(
    "TrajectoryPoint", "t_s x y theta vx vy omega distance_m"
)


def angle_delta(current, previous):
    """Chênh lệch góc đã chuẩn hoá về [-pi, pi]."""
    return math.atan2(math.sin(current - previous), math.cos(current - previous))


def body_to_world_velocity(vx, vy, theta):
    """Xoay vector vận tốc thân robot sang hệ tọa độ thế giới."""
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    return (vx * cos_t - vy * sin_t, vx * sin_t + vy * cos_t)


class TrajectoryHistory(object):
    """Lịch sử quỹ đạo có lấy mẫu và giới hạn bộ nhớ.

    - Chỉ thêm điểm khi robot đã di chuyển hoặc xoay đủ ngưỡng.
    - `current` luôn là pose mới nhất, kể cả khi chưa đủ ngưỡng để thêm điểm.
    - `total_distance_m` lấy từ odometry; `trail_distance_m` là độ dài đa giác
      của các điểm đã lấy mẫu.
    """

    def __init__(
        self,
        max_points=12000,
        min_distance_m=0.005,
        min_heading_rad=math.radians(0.5),
    ):
        self.max_points = max(2, int(max_points))
        self.min_distance_m = max(0.0, float(min_distance_m))
        self.min_heading_rad = max(0.0, float(min_heading_rad))
        self._points = deque(maxlen=self.max_points)
        self._current = None
        self._origin = None
        self._total_distance_m = 0.0
        self._trail_distance_m = 0.0
        self._redraw_required = True

    def __len__(self):
        return len(self._points)

    def __iter__(self):
        return iter(self._points)

    @property
    def points(self):
        return list(self._points)

    @property
    def current(self):
        return self._current

    @property
    def start(self):
        if self._origin is not None:
            return self._origin
        return self._points[0] if self._points else self._current

    @property
    def redraw_required(self):
        return self._redraw_required

    def consume_redraw(self):
        """Trả về True một lần nếu cần vẽ lại toàn bộ bản đồ."""
        value = self._redraw_required
        self._redraw_required = False
        return value

    def reset_trail(
        self,
        t_s=0.0,
        x=0.0,
        y=0.0,
        theta=0.0,
        vx=0.0,
        vy=0.0,
        omega=0.0,
        distance_m=None,
    ):
        """Xoá trail và đặt điểm bắt đầu mới; không đụng odometry của robot."""
        self._points.clear()
        self._trail_distance_m = 0.0
        if distance_m is not None and self._finite(distance_m):
            self._total_distance_m = max(0.0, float(distance_m))
        point = self._point(t_s, x, y, theta, vx, vy, omega, self._total_distance_m)
        if point is None:
            return False
        self._current = point
        self._origin = point
        self._points.append(point)
        self._redraw_required = True
        return True

    def update(
        self,
        t_s,
        x,
        y,
        theta,
        vx=0.0,
        vy=0.0,
        omega=0.0,
        distance_m=None,
        force=False,
    ):
        """Cập nhật pose hiện tại; trả về True nếu có thêm mẫu mới."""
        if distance_m is not None and self._finite(distance_m):
            self._total_distance_m = max(0.0, float(distance_m))

        point = self._point(t_s, x, y, theta, vx, vy, omega, self._total_distance_m)
        if point is None:
            return False

        if not self._points:
            self._current = point
            self._origin = point
            self._points.append(point)
            self._redraw_required = True
            return True

        previous = self._points[-1]
        moved = math.hypot(point.x - previous.x, point.y - previous.y)
        turned = abs(angle_delta(point.theta, previous.theta))
        self._current = point
        if not force and moved < self.min_distance_m and turned < self.min_heading_rad:
            return False

        if len(self._points) >= self.max_points:
            self._redraw_required = True
        self._points.append(point)
        self._trail_distance_m += moved
        return True

    def statistics(self):
        current = self._current
        if current is None and self._points:
            current = self._points[0]
        if current is None:
            return {
                "x": 0.0,
                "y": 0.0,
                "theta": 0.0,
                "displacement_m": 0.0,
                "total_distance_m": self._total_distance_m,
                "trail_distance_m": self._trail_distance_m,
                "samples": 0,
                "vx": 0.0,
                "vy": 0.0,
                "omega": 0.0,
            }
        first = self.start if self.start is not None else current
        return {
            "x": current.x,
            "y": current.y,
            "theta": current.theta,
            "displacement_m": math.hypot(current.x - first.x, current.y - first.y),
            "total_distance_m": self._total_distance_m,
            "trail_distance_m": self._trail_distance_m,
            "samples": len(self._points),
            "vx": current.vx,
            "vy": current.vy,
            "omega": current.omega,
        }

    @staticmethod
    def _finite(*values):
        try:
            return all(math.isfinite(float(value)) for value in values)
        except (TypeError, ValueError):
            return False

    def _point(self, t_s, x, y, theta, vx, vy, omega, distance_m):
        if not self._finite(t_s, x, y, theta, vx, vy, omega):
            return None
        return TrajectoryPoint(
            float(t_s),
            float(x),
            float(y),
            float(theta),
            float(vx),
            float(vy),
            float(omega),
            float(distance_m),
        )


class MapViewport(object):
    """Chuyển đổi tọa độ world ↔ screen với tỷ lệ X/Y bằng nhau."""

    MIN_SCALE = 2.0
    MAX_SCALE = 2000.0

    def __init__(self, width=1, height=1, center_x=0.0, center_y=0.0,
                 pixels_per_m=100.0, rotation_deg=0.0):
        self.width = max(1, int(width))
        self.height = max(1, int(height))
        self.center_x = float(center_x)
        self.center_y = float(center_y)
        self.pixels_per_m = float(pixels_per_m)
        self.rotation_deg = float(rotation_deg)
        radians = math.radians(self.rotation_deg)
        self._cos_rotation = math.cos(radians)
        self._sin_rotation = math.sin(radians)

    def copy(self):
        return MapViewport(
            self.width,
            self.height,
            self.center_x,
            self.center_y,
            self.pixels_per_m,
            self.rotation_deg,
        )

    def set_size(self, width, height):
        self.width = max(1, int(width))
        self.height = max(1, int(height))

    def rotate_delta(self, dx, dy):
        dx = float(dx)
        dy = float(dy)
        return (
            self._cos_rotation * dx + self._sin_rotation * dy,
            self._sin_rotation * dx - self._cos_rotation * dy,
        )

    def world_to_screen(self, x, y):
        rotated_x, rotated_y = self.rotate_delta(
            float(x) - self.center_x, float(y) - self.center_y
        )
        return (
            self.width / 2.0 + rotated_x * self.pixels_per_m,
            self.height / 2.0 + rotated_y * self.pixels_per_m,
        )

    def screen_to_world(self, x, y):
        world_dx, world_dy = self.rotate_delta(
            float(x) - self.width / 2.0, float(y) - self.height / 2.0
        )
        return (
            self.center_x + world_dx / self.pixels_per_m,
            self.center_y + world_dy / self.pixels_per_m,
        )

    def zoom(self, factor, anchor=None):
        factor = float(factor)
        if factor <= 0.0 or not math.isfinite(factor):
            return
        if anchor is None:
            anchor = (self.width / 2.0, self.height / 2.0)
        before = self.screen_to_world(anchor[0], anchor[1])
        scale = self.pixels_per_m * factor
        self.pixels_per_m = min(self.MAX_SCALE, max(self.MIN_SCALE, scale))
        after = self.screen_to_world(anchor[0], anchor[1])
        self.center_x += before[0] - after[0]
        self.center_y += before[1] - after[1]

    def pan_pixels(self, dx, dy):
        world_dx, world_dy = self.rotate_delta(dx, dy)
        self.center_x -= world_dx / self.pixels_per_m
        self.center_y -= world_dy / self.pixels_per_m

    def center_on(self, x, y):
        self.center_x = float(x)
        self.center_y = float(y)

    def fit(self, points, padding=30.0, default_scale=100.0):
        """Fit các điểm vào khung nhìn, giữ đúng tỷ lệ X/Y."""
        points = list(points)
        if not points:
            self.center_x = 0.0
            self.center_y = 0.0
            self.pixels_per_m = default_scale
            return
        xs = [point.x for point in points]
        ys = [point.y for point in points]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        self.center_x = (min_x + max_x) / 2.0
        self.center_y = (min_y + max_y) / 2.0

        rotated = [
            self.rotate_delta(point.x - self.center_x, point.y - self.center_y)
            for point in points
        ]
        rotated_x = [item[0] for item in rotated]
        rotated_y = [item[1] for item in rotated]
        span_x = max(rotated_x) - min(rotated_x)
        span_y = max(rotated_y) - min(rotated_y)
        available_w = max(self.width - 2.0 * padding, 10.0)
        available_h = max(self.height - 2.0 * padding, 10.0)
        if span_x <= 1e-9 and span_y <= 1e-9:
            scale = default_scale
        else:
            scale_x = available_w / span_x if span_x > 1e-9 else float("inf")
            scale_y = available_h / span_y if span_y > 1e-9 else float("inf")
            scale = min(scale_x, scale_y)
        self.pixels_per_m = min(self.MAX_SCALE, max(self.MIN_SCALE, scale))
