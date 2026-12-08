import numpy as np

__all__ = [
    'OculusProperty',
    'crop_far_rows',
    'effective_range_geometry',
]


class OculusProperty(object):
    def __init__(self, tilt_angle_deg: float = 0.0):
        # model
        self.model = ""

        # range bins: [r1, ..., rn]
        self.num_ranges = None
        self.ranges = None
        # r[i] - r[i - 1]
        self.range_resolution = None
        # n * resolution (set from sonar data during initialization)
        self.range_max = None

        # bearings: [b1, ..., bm]
        self.num_beams = None
        # rad
        self.bearings = None
        # b[m] - b[1]
        self.horizontal_fov = np.radians(130.)
        # mean: (b[m] - b[1]) / m
        self.angular_resolution = None
        # rad
        self.vertical_fov = None

        # Tilt angle for FLS (Forward Looking Sonar)
        self.tilt_angle_deg = tilt_angle_deg
        self.tilt_angle_rad = np.deg2rad(tilt_angle_deg)

        # 경사거리 → 수평거리 투영 방식과 그 입력(고도계). slam_node 가 설정한다.
        # 'legacy' 는 아무도 설정하지 않았을 때의 기존 동작이다.
        self.projection = 'legacy'
        self.altitude_m = None

    def __str__(self):
        d = dict(self.__dict__)
        d["angular_resolution"] = np.degrees(d["angular_resolution"])
        d["horizontal_fov"] = np.degrees(d["horizontal_fov"])
        d["vertical_fov"] = np.degrees(d["vertical_fov"])
        return (
            "\n===============================\n"
            "         Oculus Property\n"
            "===============================\n"
            "Model: {model:>24}\n"
            "#Ranges: {num_ranges:>22.0f}\n"
            "Range resolution: {range_resolution:>12.2f}m\n"
            "#Bearings: {num_beams:>21}\n"
            "Angular resolution: {angular_resolution:>8.1f}deg\n"
            "Horizontal aperture: {horizontal_fov:>7.1f}deg\n"
            "Vertical aperture: {vertical_fov:>9.1f}deg\n"
            "===============================\n".format(**d)
        )


def effective_range_geometry(range_min, range_max, num_bins, effective_range_max):
    """Polar geometry of a sonar cut down to a shorter effective range.

    Rows are FAR-first: row i sits at
    ``range_max - i / (num_bins - 1) * (range_max - range_min)``. Dropping the
    ``crop`` farthest rows keeps that row spacing, so the kept image is a sonar
    with ``num_bins - crop`` bins and range_max moved to the first kept row.

    Args:
        range_min (float): m, nearest row
        range_max (float): m, farthest row
        num_bins (int): rows of the recorded polar image
        effective_range_max (float): m, wanted maximum range; 0 / None = off

    Returns:
        ``(num_bins, range_max, crop)`` of the cut-down sonar, or None when the
        limit is off, not strictly inside (range_min, range_max), rounds to no
        cropped row at all, or would leave fewer than 2 rows. None means "no
        crop": nothing downstream changes.
    """
    if not effective_range_max or not range_min < effective_range_max < range_max:
        return None
    crop = int(round((range_max - effective_range_max) / (range_max - range_min) * (num_bins - 1)))
    new_bins = num_bins - crop
    if crop == 0 or new_bins < 2:
        return None
    new_range_max = range_max - crop / (num_bins - 1) * (range_max - range_min)
    return new_bins, float(new_range_max), crop


def crop_far_rows(polar_img, num_bins):
    """Keep the ``num_bins`` nearest rows of a FAR-first polar image.

    Args:
        polar_img (np.ndarray): (rows, beams) polar sonar image, row 0 = farthest
        num_bins (int): rows to keep

    Returns:
        np.ndarray: a view of the nearest ``num_bins`` rows (the image itself
        when it is not taller than that).
    """
    if polar_img.shape[0] > num_bins:
        return polar_img[polar_img.shape[0] - num_bins:, :]
    return polar_img

