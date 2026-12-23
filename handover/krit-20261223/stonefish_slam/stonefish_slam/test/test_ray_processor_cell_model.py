# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later
"""The C++ ray processor against the model written out a second time in numpy.

`cell_model_reference.Reference` holds the model as the documentation states it
(one evidence per voxel per image; free only once all 27 sub-cells have been
seen empty and this image saw at least one; a return shared over its vertical
arc with the prior `voxel / range_max`). Every voxel the sonar can reach is
compared after every image, so a change of any of those rules shows up as a
voxel count, not as a score.

The octree is taken out of the comparison: adaptive_update off and the clamps
wide, so that the stored value is the plain sum of the increments.
"""
import importlib
import math

import numpy as np
import pytest

from cell_model_reference import Reference

VOXEL = 0.3
BEAMS, ROWS, STEP = 32, 40, 2
RANGE_MIN, RANGE_MAX = 0.5, 6.0
RANGE_RESOLUTION = (RANGE_MAX - RANGE_MIN) / ROWS
FOV_DEG, APERTURE = 60.0, math.radians(20.0)
THRESHOLD = 35
LOG_ODDS_FREE, LOG_ODDS_OCCUPIED, LAMBDA = -2.0, 2.0, 0.5


def _extension(name):
    try:
        return importlib.import_module(f"stonefish_slam.{name}")
    except ImportError:
        pytest.skip(f"{name} extension not staged")


def _row(range_m):
    return int(round((RANGE_MAX - range_m) / RANGE_RESOLUTION))


def _pose(x, y, z, yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw), math.cos(pitch),
                              math.sin(pitch), math.cos(roll), math.sin(roll))
    transform = np.eye(4)
    transform[:3, :3] = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
                         @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
                         @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    transform[:3, 3] = [x, y, z]
    return transform


POSE_A = _pose(0.37, -0.21, 0.13, 0.30, 0.10, -0.05)
POSE_B = _pose(0.61, -0.12, 0.19, 0.36, 0.07, -0.02)


def _scene():
    """A wall from 3 m to 4 m in most beams, one beam with a nearer return, two beams with none."""
    image = np.zeros((ROWS, BEAMS), np.uint8)
    image[_row(4.0):_row(3.0) + 1, :] = 200
    image[_row(2.0), 10] = 120
    image[:, 20] = 0
    image[:, 22] = 3            # below the threshold: as good as nothing
    return image


def _near_wall():
    """The same sonar with a wall at 1.5-2 m: returns where the first scene saw water."""
    image = np.zeros((ROWS, BEAMS), np.uint8)
    image[_row(2.0):_row(1.5) + 1, :] = 200
    return image


def _keys_around(*transforms):
    """Every voxel within reach of any of the sonar positions."""
    origins = np.array([t[:3, 3] for t in transforms])
    span = RANGE_MAX + 2 * VOXEL
    low = np.floor((origins.min(0) - span) / VOXEL).astype(int)
    high = np.floor((origins.max(0) + span) / VOXEL).astype(int)
    keys = np.stack(np.meshgrid(*[np.arange(a, b + 1) for a, b in zip(low, high)],
                                indexing='ij'), -1).reshape(-1, 3)
    centres = (keys + 0.5) * VOXEL
    near = (np.linalg.norm(centres[:, None, :] - origins[None, :, :], axis=-1) <= span).any(1)
    return keys[near]


def _pair():
    octree_mapping, ray_processor = _extension("octree_mapping"), _extension("ray_processor")
    tree = octree_mapping.OctreeMapping(VOXEL)
    tree.set_adaptive_params(enable=False, threshold=0.5, max_ratio=0.3)
    tree.set_clamping_thresholds(1e-4, 1.0 - 1e-4)
    config = ray_processor.RayProcessorConfig()
    config.range_min, config.range_max = RANGE_MIN, RANGE_MAX
    config.range_resolution = RANGE_RESOLUTION
    config.horizontal_fov = FOV_DEG            # degrees
    config.vertical_fov = APERTURE             # radians
    config.voxel_resolution = VOXEL
    config.bearing_step = STEP
    config.intensity_threshold = THRESHOLD
    config.log_odds_free, config.log_odds_occupied = LOG_ODDS_FREE, LOG_ODDS_OCCUPIED
    config.use_range_weighting, config.lambda_decay = True, LAMBDA
    config.update_method = 0
    processor = ray_processor.RayProcessor(octree=tree, config=config)
    reference = Reference(
        voxel=VOXEL, range_min=RANGE_MIN, range_max=RANGE_MAX, range_resolution=RANGE_RESOLUTION,
        fov=math.radians(FOV_DEG), aperture=APERTURE, bearing_step=STEP, threshold=THRESHOLD,
        log_odds_free=LOG_ODDS_FREE, log_odds_occupied=LOG_ODDS_OCCUPIED, lambda_decay=LAMBDA)
    return tree, processor, reference


def _assert_same_map(tree, reference, keys):
    """Every voxel in reach holds the reference value; nothing else is in the tree."""
    stored = np.array([tree.query_cell(*((np.array(k) + 0.5) * VOXEL)) for k in keys])
    expected = np.array([reference.log_odds.get(tuple(k), np.nan) for k in keys])
    touched = ~np.isnan(expected)
    assert np.all(stored[~touched] == 0.5), (
        f"{int((stored[~touched] != 0.5).sum())} voxels changed that the model leaves alone")
    got = np.log(stored[touched] / (1.0 - stored[touched]))
    worst = np.abs(got - expected[touched]).max()
    assert worst < 1e-5, f"a voxel is off the model by {worst} log-odds"
    leaves = tree.get_occupied_cells(threshold=0.0)
    in_tree = {tuple(k) for k in np.floor(leaves[:, :3] / VOXEL).astype(int)}
    assert in_tree == set(reference.log_odds), "the tree and the model touched different voxels"


def test_every_voxel_matches_the_model_image_after_image():
    tree, processor, reference = _pair()
    keys = _keys_around(POSE_A, POSE_B)
    scene, near_wall = _scene(), _near_wall()

    first = reference.process(scene, POSE_A, keys)
    processor.process_sonar_image(scene, POSE_A)
    _assert_same_map(tree, reference, keys)

    kinds = [kind for kind, _ in first.values()]
    partly = {k for k, bits in reference.cover.items() if bits.any() and not bits.all()}
    assert kinds.count('miss') > 50 and kinds.count('return') > 50, "the scene exercises too little"
    # The rule a centre-only test of free space would break: a voxel seen empty only in
    # part gets no free evidence, however much of it was seen.
    assert len(partly) > 100
    assert all(key not in first or first[key][0] == 'return' for key in partly)

    second = reference.process(scene, POSE_B, keys)
    processor.process_sonar_image(scene, POSE_B)
    _assert_same_map(tree, reference, keys)
    twice = [k for k, (kind, _) in second.items() if kind == 'miss' and k in first and first[k][0] == 'miss']
    completed = [k for k, (kind, _) in second.items() if kind == 'miss' and k in partly]
    assert len(twice) > 50, "no voxel was freed by both images"
    assert len(completed) > 20, "no voxel had its cover completed by the second image"
    returned_twice = [k for k, (kind, _) in second.items() if kind == 'return' and k in first]
    assert len(returned_twice) > 20, "no voxel shared a return against evidence already in the map"

    # A wall where the map has only seen water. Voxels already known empty keep getting
    # a miss when any part of them is seen empty, and a return at their centre is dropped.
    reference.process(near_wall, POSE_B, keys)
    processor.process_sonar_image(near_wall, POSE_B)
    _assert_same_map(tree, reference, keys)
    assert reference.discarded_returns > 0, "the scene never put a return on a voxel known empty"


def test_clear_free_cover_forgets_what_was_seen_empty():
    tree, processor, kept = _pair()
    _, _, forgotten = _pair()
    keys = _keys_around(POSE_A, POSE_B)
    scene = _scene()

    processor.process_sonar_image(scene, POSE_A)
    for reference in (kept, forgotten):
        reference.process(scene, POSE_A, keys)

    processor.clear_free_cover()
    forgotten.cover.clear()
    processor.process_sonar_image(scene, POSE_B)
    for reference in (kept, forgotten):
        reference.process(scene, POSE_B, keys)

    _assert_same_map(tree, forgotten, keys)
    differ = [k for k in kept.log_odds
              if abs(kept.log_odds[k] - forgotten.log_odds.get(k, 0.0)) > 1e-9]
    assert len(differ) > 20, "clearing the cover made no difference in this scene"


def test_a_lone_candidate_gets_the_configured_increments():
    """`Sensor::from_log_odds`: with nothing else on the arc the two increments come back."""
    _, _, reference = _pair()
    assert reference.miss == LOG_ODDS_FREE
    assert reference._return_log_odds(1.0) == pytest.approx(LOG_ODDS_OCCUPIED, abs=1e-12)
    # Sharing only ever lowers a return, and an arc full of unknown voxels lowers it by the prior.
    unknown = 1.0 - reference.p_detect * VOXEL / RANGE_MAX
    assert 0.0 < reference._return_log_odds(unknown ** 12) < LOG_ODDS_OCCUPIED


@pytest.mark.parametrize("field,value", [
    ("log_odds_free", 0.0), ("log_odds_occupied", 0.0), ("vertical_fov", 0.0),
    ("voxel_resolution", 0.0), ("bearing_step", 0), ("range_max", RANGE_MIN)])
def test_a_configuration_the_model_cannot_use_is_refused(field, value):
    """Each of these turned into 0/0 or an endless loop inside the model; a NaN in the octree stays."""
    octree_mapping, ray_processor = _extension("octree_mapping"), _extension("ray_processor")
    config = ray_processor.RayProcessorConfig()
    setattr(config, field, value)
    with pytest.raises(ValueError):
        ray_processor.RayProcessor(octree=octree_mapping.OctreeMapping(VOXEL), config=config)


def test_a_pose_that_is_not_finite_is_refused_and_leaves_the_map_alone():
    tree, processor, _ = _pair()
    pose = POSE_A.copy()
    pose[0, 3] = np.nan
    with pytest.raises(RuntimeError):
        processor.process_sonar_image(_scene(), pose)
    assert len(tree.get_occupied_cells(threshold=0.0)) == 0
