"""Read-only tracing of the original planner. No alternative planner implementation."""
import inspect
import sys
import math
import numpy as np


def record_plan(route_module, floor, start, spacing):
    source, offset = inspect.getsourcelines(route_module.component_sweep)
    option_line = next((offset+i for i,line in enumerate(source) if 'options.append((route_cost(pose,piece),piece))' in line),None)
    build_source, build_offset = inspect.getsourcelines(route_module.build_sweep)
    commit_line = next((build_offset+i for i,line in enumerate(build_source) if 'result.extend(piece);pose=' in line),None)
    close_line = next((build_offset+i for i,line in enumerate(build_source) if 'result.extend(closing);result.closed_loop=True' in line),None)
    if None in (option_line,commit_line,close_line):
        raise RuntimeError('Planner source differs from the supported component_sweep/build_sweep version. Use commit 4508126 or compatible source.')
    evaluations=[]; selected=[]; closing=[]; by_id={}; stack={}
    def trace(frame,event,arg):
        if event!='call':return None
        if frame.f_code is route_module.component_sweep.__code__:
            item={'pose':list(frame.f_locals['pose']), 'mask':frame.f_locals['local'].copy(), 'options':[]}
            evaluations.append(item);stack[id(frame)]=item
            def inner(f,e,a):
                loc=f.f_locals
                if e=='line' and f.f_lineno==option_line:
                    piece=loc['piece']
                    # Keep objects alive so identity cannot be reused.
                    ordered=[[tuple(cell) for cell in strip] for strip in loc['ordered']]
                    connector=[list(q) for q in loc['connector']]
                    option=dict(piece=piece,strips=ordered,connector=connector,
                                cost=route_module.route_cost(loc['pose'],piece),
                                start_cell=tuple(loc['first']))
                    item['options'].append(option);by_id[id(piece)]=(item,option)
                elif e=='return':
                    if a is not None:item['chosen']=by_id.get(id(a[0]),(None,None))[1]
                    stack.pop(id(f),None)
                return inner
            return inner
        if frame.f_code is route_module.build_sweep.__code__:
            def inner(f,e,a):
                if e=='line' and f.f_lineno==commit_line:
                    entry=by_id.get(id(f.f_locals['piece']))
                    if entry:selected.append(entry)
                elif e=='line' and f.f_lineno==close_line:
                    closing.extend([list(q) for q in f.f_locals['closing']])
                return inner
            return inner
        return None
    # Trace only the two planner functions. A* and collision checks are untouched.
    previous=sys.gettrace();sys.settrace(trace)
    try:result=route_module.build_sweep(floor,start,spacing)
    finally:sys.settrace(previous)
    return dict(result=result,evaluations=evaluations,selected=selected,closing=closing)
