import csv
import json

import pytest

from fpv_course.metrics import MissionMetrics


def test_travelled_distance():
    metrics = MissionMetrics()
    metrics.add_position(0.0, 0.0)
    metrics.add_position(3.0, 4.0)
    metrics.add_position(3.0, 5.0)
    assert metrics.travelled == pytest.approx(6.0)


def test_min_distance():
    metrics = MissionMetrics()
    metrics.add_lidar_distance(None)
    metrics.add_lidar_distance(1.5)
    metrics.add_lidar_distance(0.7)
    metrics.add_lidar_distance(2.0)
    assert metrics.min_distance == 0.7


def test_summary_counts_replans():
    metrics = MissionMetrics()
    metrics.add_plan(0, False, 5.0, 10.0, 100, 8, 2, 3)
    metrics.add_plan(0, True, 6.0, 12.0, 120, 9, 1, 4)
    metrics.add_plan(1, False, 4.0, 8.0, 80, 5, 3, 2)
    summary = metrics.summary()
    assert summary['planned_length_m'] == pytest.approx(9.0)
    assert summary['planning_time_ms'] == pytest.approx(30.0)
    assert summary['expanded_cells'] == 300
    assert summary['replans'] == 1
    assert summary['turns'] == 5


def test_summary_errors_and_duration():
    metrics = MissionMetrics()
    metrics.waypoint_results = [{'error': 0.1}, {'error': 0.3}]
    metrics.start_time = 10.0
    metrics.end_time = 70.0
    summary = metrics.summary()
    assert summary['mean_error_m'] == pytest.approx(0.2)
    assert summary['max_error_m'] == pytest.approx(0.3)
    assert summary['duration_s'] == pytest.approx(60.0)


def test_empty_summary():
    summary = MissionMetrics().summary()
    assert summary['mean_error_m'] is None
    assert summary['duration_s'] is None
    assert not summary['success']


def test_save_files(tmp_path):
    metrics = MissionMetrics()
    metrics.success = True
    metrics.save(str(tmp_path), 'run1', {'safety_margin': 0.6})
    metrics.save(str(tmp_path), 'run2', {'safety_margin': 0.7})

    with open(tmp_path / 'run1.json') as file:
        report = json.load(file)
    assert report['params']['safety_margin'] == 0.6
    assert report['summary']['success']

    with open(tmp_path / 'results.csv') as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == 2
    assert rows[1]['run_name'] == 'run2'
