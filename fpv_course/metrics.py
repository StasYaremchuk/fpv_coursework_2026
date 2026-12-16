import csv
import json
import math
import os


class MissionMetrics:

    def __init__(self):
        self.plans = []
        self.travelled = 0.0
        self.last_position = None
        self.min_distance = None
        self.start_time = None
        self.end_time = None
        self.waypoint_results = []
        self.success = False
        self.end_reason = ''

    def add_plan(self, waypoint, is_replan, length, time_ms, expanded, straight, diagonal, turns):
        self.plans.append({
            'waypoint': waypoint,
            'is_replan': is_replan,
            'length': length,
            'time_ms': time_ms,
            'expanded': expanded,
            'straight': straight,
            'diagonal': diagonal,
            'turns': turns,
        })

    def add_position(self, x, y):
        if self.last_position is not None:
            self.travelled += math.dist(self.last_position, (x, y))
        self.last_position = (x, y)

    def add_lidar_distance(self, distance):
        if distance is None:
            return
        if self.min_distance is None or distance < self.min_distance:
            self.min_distance = distance

    def summary(self):
        planned_length = 0.0
        straight = 0
        diagonal = 0
        turns = 0
        planning_time = 0.0
        expanded = 0
        replans = 0
        for plan in self.plans:
            planning_time += plan['time_ms']
            expanded += plan['expanded']
            if plan['is_replan']:
                replans += 1
            else:
                planned_length += plan['length']
                straight += plan['straight']
                diagonal += plan['diagonal']
                turns += plan['turns']

        errors = []
        for result in self.waypoint_results:
            errors.append(result['error'])
        mean_error = None
        max_error = None
        if len(errors) > 0:
            mean_error = sum(errors) / len(errors)
            max_error = max(errors)

        duration = None
        if self.start_time is not None and self.end_time is not None:
            duration = self.end_time - self.start_time

        return {
            'planned_length_m': planned_length,
            'travelled_m': self.travelled,
            'planning_time_ms': planning_time,
            'expanded_cells': expanded,
            'replans': replans,
            'straight_moves': straight,
            'diagonal_moves': diagonal,
            'turns': turns,
            'duration_s': duration,
            'min_distance_m': self.min_distance,
            'mean_error_m': mean_error,
            'max_error_m': max_error,
            'waypoints_reached': len(self.waypoint_results),
            'success': self.success,
            'end_reason': self.end_reason,
        }

    def save(self, folder, run_name, params):
        folder = os.path.expanduser(folder)
        os.makedirs(folder, exist_ok=True)
        summary = self.summary()

        report = {
            'run_name': run_name,
            'params': params,
            'summary': summary,
            'waypoints': self.waypoint_results,
            'plans': self.plans,
        }
        with open(os.path.join(folder, run_name + '.json'), 'w') as file:
            json.dump(report, file, indent=2)

        row = {'run_name': run_name}
        row.update(params)
        row.update(summary)
        csv_path = os.path.join(folder, 'results.csv')
        is_new = not os.path.exists(csv_path)
        with open(csv_path, 'a', newline='') as file:
            writer = csv.DictWriter(file, fieldnames=list(row.keys()))
            if is_new:
                writer.writeheader()
            writer.writerow(row)
