# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""A dataset on disk calibrated by the command-line tools: read-only, then saved, then again."""

import os

from camera_robot_calibration import dataset, hand_eye_dataset, results_io, transforms
from camera_robot_calibration.cli import hand_eye_report, make_board
from camera_robot_calibration.config_loader import ConfigError
import dataset_synthetic
import hand_eye_synthetic as synthetic
import numpy as np
from PIL import Image
import pytest
import yaml


def written(root):
    return sorted(str(path.relative_to(root)) for path in root.rglob('*') if path.is_file())


def test_the_report_writes_nothing_and_finds_the_camera(tmp_path, capsys):
    root = tmp_path / 'cell'
    intrinsics = dataset_synthetic.hand_eye_dataset(root)
    before = written(root)
    assert hand_eye_report.main([str(root), '--intrinsics', intrinsics, '--json']) == 0
    content = yaml.safe_load(capsys.readouterr().out)
    distance, angle = transforms.difference(np.array(content['transform_matrix']),
                                            synthetic.CAMERA_IN_BASE)
    assert distance < 0.002 and angle < 0.1 and written(root) == before
    assert content['robot_model'] == 'test_robot' and content['cell'] == 'test_cell'
    assert content['base_frame'] == 'base_link' and content['eye_in_hand'] is False


def test_writing_saves_everything_and_a_second_save_keeps_the_first(tmp_path, monkeypatch):
    root = tmp_path / 'cell'
    intrinsics = dataset_synthetic.hand_eye_dataset(root)
    assert hand_eye_report.main([str(root), '--intrinsics', intrinsics, '--write']) == 0
    results = dataset.folder_of(str(root), 'results')
    first = sorted(os.listdir(results))
    assert 'camera_extrinsics.yaml' in first and len(first) == 2
    dated = os.path.join(results, [name for name in first if name != 'camera_extrinsics.yaml'][0])
    kept = open(dated, 'rb').read()
    poses = sorted(os.listdir(dataset.folder_of(str(root), 'board_poses')))
    assert 'calibration_pairs.yaml' in poses and any(name.endswith('_detected.jpg')
                                                     for name in poses)
    pairs = yaml.safe_load(open(os.path.join(dataset.folder_of(str(root), 'board_poses'),
                                             'calibration_pairs.yaml')))
    assert all(len(view['image_points']) == len(view['object_points']) for view in pairs['views'])
    later = results_io.time.time() + 10.0
    monkeypatch.setattr(results_io.time, 'time', lambda: later)
    assert hand_eye_report.main([str(root), '--intrinsics', intrinsics, '--write']) == 0
    assert len(os.listdir(results)) == 3 and open(dated, 'rb').read() == kept
    assert os.path.isdir(root / 'archive')


def test_intrinsics_of_another_camera_fail_fast(tmp_path):
    root = tmp_path / 'cell'
    intrinsics = dataset_synthetic.hand_eye_dataset(root)
    manifest = dataset.read_manifest(str(root))
    manifest['camera']['serial'] = '999'
    dataset.write_manifest(str(root), manifest)
    with pytest.raises(ConfigError, match='intrinsics are of the camera'):
        hand_eye_dataset.compute(str(root), intrinsics, True, lambda text: None)


def test_a_board_is_printed_to_exact_scale(tmp_path):
    boards = tmp_path / 'boards.yaml'
    boards.write_text(yaml.safe_dump({'boards': {'test': dataset_synthetic.CHARUCO}}))
    output = tmp_path / 'board.png'
    dpi = 300
    assert make_board.main([str(boards), 'test', '--dpi', str(dpi), '--output', str(output)]) == 0
    image = Image.open(output)
    columns = dataset_synthetic.CHARUCO['columns']
    expected = columns * round(0.02 * dpi / 0.0254) + 2 * round(0.012 * dpi / 0.0254)
    assert image.size[0] == expected and round(image.info['dpi'][0]) == dpi


def test_a_board_of_a_catalogue_is_printed_as_a_flat_one(tmp_path):
    flat, catalogue = tmp_path / 'flat.yaml', tmp_path / 'catalogue.yaml'
    flat.write_text(yaml.safe_dump({'boards': {'test': dataset_synthetic.CHARUCO}}))
    catalogue.write_text(yaml.safe_dump({'boards': {'test': {
        'definition': dataset_synthetic.CHARUCO, 'measured': False, 'files': []}}}))
    assert make_board.definition_of(str(catalogue), 'test') == \
        make_board.definition_of(str(flat), 'test')
