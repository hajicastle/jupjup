"""Copy the original ROS-independent planner and resolved map into this project."""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('repo', type=Path, help='Existing Capstone2_project checkout')
    p.add_argument('--map', type=Path, default=Path('config/patrol_fixed_astar_sim.yaml'))
    p.add_argument('--start', nargs=3, type=float, metavar=('X','Y','YAW_DEG'))
    p.add_argument('--resolved-json', type=Path, help='Optional already-resolved geometry JSON from this tool')
    args = p.parse_args()
    repo = args.repo.expanduser().resolve()
    source = repo / 'ros2_ws/src/robot_autonomy/robot_autonomy'
    for filename in ('fixed_route.py','footprint_map.py','patrol_core.py'):
        if not (source / filename).is_file():
            p.error(f'Original source missing: {source / filename}')
    map_path = args.map if args.map.is_absolute() else repo / args.map
    if args.resolved_json:
        data = json.loads(args.resolved_json.read_text())
    else:
        # Use original checkout's geometry resolution, not guessed robot dimensions.
        sys.path.insert(0, str(source.parent))
        sys.path.insert(0, str(repo / 'ros2_ws/src/robot_bringup'))
        from robot_autonomy.patrol_config import load_patrol, load_patrol_calibration, coverage_view
        settings = load_patrol(map_path)
        calibration = load_patrol_calibration(settings)
        footprint = calibration.get('footprint_base_xy_m')
        if footprint is None:
            raise RuntimeError('Original fixed planner requires resolved polygon footprint')
        data = dict(boundary=settings['boundary'], obstacles=settings.get('obstacles',[]),
                    resolution_m=settings.get('resolution_m',.02), margin_m=settings.get('margin_m',.05),
                    footprint_base_xy_m=footprint, axle_offset=settings.get('drive_axle_offset_xy_m',[0.,0.]),
                    view=list(coverage_view(settings,calibration)), overlap=settings.get('coverage_overlap',.3),
                    map_source=str(map_path), calibration_source=settings['calibration'])
        # Use the same nominal simulator spawn (not the live ArUco estimate).
        from robot_bringup.patrol_scenario import scene_settings
        data['start'] = list(scene_settings(settings, calibration)['sim_spawn_pose_map'])
        data['start_source'] = 'nominal_sim_spawn'
    if args.start:
        import math
        data['start'] = [args.start[0], args.start[1], math.radians(args.start[2])]
        data['start_source'] = 'user_supplied_map_pose'
    data['source_commit'] = subprocess.run(['git','-C',str(repo),'rev-parse','HEAD'],capture_output=True,text=True).stdout.strip()
    target = ROOT/'original'; target.mkdir(exist_ok=True)
    (target/'__init__.py').write_text('')
    hashes={}
    for filename in ('fixed_route.py','footprint_map.py','patrol_core.py'):
        shutil.copyfile(source/filename,target/filename)
        hashes[filename]=hashlib.sha256((target/filename).read_bytes()).hexdigest()
    data['source_sha256']=hashes
    (ROOT/'map.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
    print('Copied exact source and resolved map into',ROOT)
    print('Commit:',data['source_commit'])
    print('Footprint:',data['footprint_base_xy_m'])
    print('Use a measured initial map pose for an exact run; otherwise the viewer uses the nominal simulator spawn.')

if __name__=='__main__':main()
