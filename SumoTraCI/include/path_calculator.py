from typing import List, Sequence, Tuple
import math

# Pure-Python geometry: for 2D points, building numpy arrays per point is several
# times slower than plain float arithmetic, and these functions run for every
# vehicle on every simulation step.

Point = Tuple[float, float]


def calculate_distance(point1: Point, point2: Point) -> float:
    """Calculate the Euclidean distance between two points."""
    return math.hypot(point1[0] - point2[0], point1[1] - point2[1])


def flatten_and_remove_duplicates(point_list: List[List[Point]]) -> List[Point]:
    """Flatten a list of lists of points and remove duplicates."""
    unique_points = set()
    flattened_points = []
    for sublist in point_list:
        for point in sublist:
            if point not in unique_points:
                unique_points.add(point)
                flattened_points.append(point)
    return flattened_points


def closest_segment_index(points: Sequence[Point], position: Point) -> int:
    """Index i of the polyline segment points[i] -> points[i+1] closest to position."""
    px, py = position
    min_dist_sq = float('inf')
    best = 0
    for i in range(len(points) - 1):
        x1, y1 = points[i]
        x2, y2 = points[i + 1]
        dx, dy = x2 - x1, y2 - y1
        len_sq = dx * dx + dy * dy
        if len_sq < 1e-18:
            t = 0.0
        else:
            t = ((px - x1) * dx + (py - y1) * dy) / len_sq
            t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
        ex = px - (x1 + t * dx)
        ey = py - (y1 + t * dy)
        d_sq = ex * ex + ey * ey
        if d_sq < min_dist_sq:
            min_dist_sq = d_sq
            best = i
    return best


def path_from_position(points: Sequence[Point], position: Point) -> List[Point]:
    """Polyline starting at position, continuing with the points ahead of it."""
    if len(points) < 2:
        return [position] + list(points)
    i = closest_segment_index(points, position)
    return [position] + list(points[i + 1:])


def find_point_at_distance(point_list: Sequence[Point], distance: float) -> Point:
    """Find a point at a specific distance along a path."""
    running_total = 0.0
    prev_x, prev_y = point_list[0]
    for x, y in point_list[1:]:
        segment_length = math.hypot(x - prev_x, y - prev_y)
        if segment_length > 1e-9 and running_total + segment_length >= distance:
            s = (distance - running_total) / segment_length
            return (prev_x + s * (x - prev_x), prev_y + s * (y - prev_y))
        running_total += segment_length
        prev_x, prev_y = x, y
    return tuple(point_list[-1])


def sample_points_along_path(point_list: Sequence[Point],
                             total_distance: float,
                             num_points: int) -> List[Point]:
    """Sample num_points evenly spaced (by arc length) points in (0, total_distance].
    The last point equals find_point_at_distance(point_list, total_distance)."""
    if num_points < 1:
        return []
    if len(point_list) < 2:
        return [tuple(point_list[-1])] * num_points

    samples = []
    t_idx = 0
    target = total_distance / num_points
    running_total = 0.0

    for (x0, y0), (x1, y1) in zip(point_list[:-1], point_list[1:]):
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-9:
            continue
        # emit every target distance that falls inside this segment
        while t_idx < num_points and target <= running_total + seg_len:
            s = (target - running_total) / seg_len
            samples.append((x0 + s * (x1 - x0), y0 + s * (y1 - y0)))
            t_idx += 1
            target = total_distance * (t_idx + 1) / num_points
        if t_idx >= num_points:
            break
        running_total += seg_len

    # path shorter than total_distance: pad with the path end (same as find_point_at_distance)
    while len(samples) < num_points:
        samples.append(tuple(point_list[-1]))
    return samples


def find_point_ahead_on_path(path: List[List[Point]], current_position: Point, distance_ahead: float) -> Point:
    """Find a point on the path that is a certain distance ahead of the current position.
    path is a list of lane shapes (list of lists of points)."""
    flat = flatten_and_remove_duplicates(path)
    return find_point_at_distance(path_from_position(flat, current_position), distance_ahead)


def find_reference_path(polyline: Sequence[Point],
                        current_position: Point,
                        distance_ahead: float,
                        num_points: int) -> List[Point]:
    """Return num_points points sampled evenly between the current position and
    distance_ahead along the polyline. polyline must already be flattened and
    de-duplicated (see flatten_and_remove_duplicates)."""
    return sample_points_along_path(path_from_position(polyline, current_position),
                                    distance_ahead, num_points)
